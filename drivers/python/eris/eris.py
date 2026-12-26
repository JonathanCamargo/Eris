""" Utilities for controlling eris from python"""
from serial import Serial

import cobs.cobs as cobs
import struct

from time import sleep, time, monotonic

from construct import *
import sys

from .protocol import parse_desc_body, crc16, DESC_TYPES


class Eris:
        """python Eris is the host-side driver for the Eris firmware on the microcontroller.
        Eris is an Arduino firmware framework for real-time data acquisition, streaming,
        and control built on an RTOS (ChibiOS or FreeRTOS).

        The firmware accepts serial commands to configure and trigger actions, and streams
        COBS-framed packets back. Three packet types are defined: 'D' (data), 'T' (text),
        and 'E' (error).

        The Data packet is a concatenation of a uint8 (len) and a user-defined record type
        described using Construct (pip install construct). The construct definition and the
        firmware's typedef MUST be consistent so the byte stream is interpreted correctly.
        With firmware that has the DESC command the driver asks the board for the layout
        itself, so format= can be left out.


        How to use:
        1. Upload a flavor to the microcontroller and verify that it accepts the streaming
           configuration command S_F (Set Features):

        	In the serial monitor try: S_F <feature1> <feature2> ... <featureN>

        	<featureN> matches a feature name registered in the flavor's streaming.cpp,
        	e.g. S_F SINE FSR EMG.

           Eris responds with "Features Ready" when the configuration is accepted.

        2. In your Python code create an Eris object. Multiple objects can interface with
           multiple microcontrollers (just use different serial ports).

        	e=Eris(['SINE','ADC'], port='COM3')

        3.a In your python code keep reading eris continuously and execute actions with the output. The output of the read function contains a dictionary with the latest list of received 'D' packets, and 'T' packets.

           while True:
           	out=e.read()
           	print(out['T']) # // prints all a list with all the text that was received
           	print(out['D']) # // prints the

        3.b (Alternative) If your computer is not that fast you might want to selectively process data from the queue in a more efficient strategy than fifo. For this, use the read_raw() function instead. This will only decode the packages to binary but won't parse the data inside. That way you save precious time and decide what to do with the binary data in your own code.


            while True:
            	out=e.read_raw()
            	for tpacket in out['T']:
            		doSomething(tpacket)

        Protocol-2 firmware (VER command) adds, all optional:
            e.params() / e.set(name, value) / e.get(name)   runtime parameters (PDESC/SET/GET)
            e.stats()                                       health report (STATS)
            e.sync_clock() / e.board_to_host(t_ms)          clock sync (TSYNC)
            crc=True                                        CRC-16 on every packet (S_CRC)
        and eris.recorder.Recorder / eris.lsl.LSLBridge build on them.
        """

        port=None

        features=None
        ispython2=True
        if (sys.version_info > (3, 0)):
            ispython2=False

        def __init__(self,features,format=None,port='/dev/ttyACM0',transport='serial',
                     crc=True,token=None):
            """Create an Eris object (features, format, port, transport).
            features:  list of feature names to activate in the streaming, matching the
                       names accepted by S_F in the firmware's streaming.cpp.
            format:    list of construct/struct format strings used to decode each feature.
                       Leave out with DESC-capable firmware: the board describes itself.
            port:      transport endpoint. For transport='serial' this is the serial port
                       ('/dev/ttyACM0', 'COM3', ...). For transport='ble' it is the BLE
                       device address or advertised name (e.g. 'Eris-Bare'). For
                       transport='wifi' it is the board's address: '192.168.1.50',
                       'eris.local', or 'host:port' (default port 5000).
            transport: 'serial' (default, USB/UART), 'ble' (Bluetooth LE NUS, for nRF52
                       firmware built with -DERIS_USE_BLE; uses the 'bleak'
                       dependency installed with the driver) or 'wifi' (ESP32
                       firmware calling SerialCom::useWiFi; raw TCP). A port
                       starting with 'socket://' selects 'wifi' on its own.
            crc:       ask the firmware to append a CRC-16 to every packet, and drop
                       packets that fail it (counted in self.crc_errors). Only used
                       when the firmware reports crc=1 in VER; ignored otherwise.
            token:     access token for a WiFi board using SerialCom::setWiFiToken().
            e.g. Eris(['SineWave'], ['float'], '/dev/ttyACM0')
                 Eris(['SineWave'], ['float'], 'Eris-Bare', transport='ble')
                 Eris(['SINE', 'ADC'], port='192.168.1.50', transport='wifi')
            """

            if type(features) != list:
                features=[features]

            if format is not None and type(format) != list:
                format=[format]
            self.features=features
            self.schemas=None       # filled by describe() when format is None
            if isinstance(port,str) and port.startswith('socket://'):
                transport='wifi'
            if transport in ('wifi','tcp'):
                # The ESP32 WiFi transport carries the exact byte stream USB does
                # on raw TCP, behind the same pyserial-style interface.
                from .tcpport import TCPPort
                self.port=TCPPort(port,token=token)
                print("Using WiFi transport at %s:%d" % (self.port.host,self.port.port))
            elif transport=='ble':
                # COBS framing and the command protocol are transport-agnostic, so the
                # BLE NUS link drops in behind the same pyserial-style interface.
                from .bleport import BLEPort
                self.port=BLEPort(port)
            elif transport=='port':
                # An already-open pyserial-style object (tests, custom links).
                self.port=port
            else:
                print("Using serial transport on port %s" % port)
                self.port=Serial(port,baudrate=12000000,timeout=1.0)

            self._Dformat=None
            self.buffer=b'' #Buffer to store incomplete packet data in the serial-RX
            self.packetTypes=['D','T','E']
            self.packetFunctions=[self.parseD,self.parseT,self.parseE]
            self._lastPackets=dict()
            self._clearLastPackets()

            # Packets read while waiting for a command's reply, kept for read().
            self._pending=[]
            # CRC handling: 'auto' strips a trailing CRC when it checks out and
            # otherwise takes the packet as is -- needed until we know the
            # board's state (a previous session may have left S_CRC ON).
            self._crc='auto'
            self.crc_errors=0
            self.decode_errors=0
            self.version=1
            self.caps={}
            self.firmware=None
            self._sync=[]           # (host_mid, board_s, rtt) clock-sync samples
            self._syncfit=None      # (a, b): host = a + b * board_s
            self._clock=monotonic

            #Open port
            sleep(0.1)
            self.sendCommand('S_OFF') #Stop any previous streaming
            # Firmware may boot in ASCII mode (see SerialCom::bootDefaults) so a
            # student sees data in the Serial Monitor without a host script.
            # The driver speaks the COBS binary protocol, so switch it back.
            self.sendCommand('S_MODE BIN')
            sleep(0.15)
            self._discard_input()

            # What does this firmware speak? No reply = protocol 1.
            ver=[]
            for attempt in range(2):        # once more if the first reply was mangled
                try:
                    ver=self._request('VER','VER ',timeout=0.6)
                except RuntimeError:
                    ver=[]      # "unknown command" from protocol-1 firmware
                    break
                if ver:
                    break
            if ver:
                self.caps=self._parseVer(ver[0])
                self.version=int(self.caps.get('proto',1))
                if self.caps.get('crc')=='1':
                    want='ON' if crc else 'OFF'
                    self._request('S_CRC '+want,'S_CRC',timeout=1.0)
                    self._crc=bool(crc)
                else:
                    self._crc=False
            else:
                self._crc=False

            info=self._request('INFO','Firmware',timeout=0.5)
            if info:
                self.firmware=info[0]
                print(self.firmware)

            cmd='S_F '+' '.join(features)
            self.sendCommand(cmd)
            sleep(0.1)

            # Build the record layout. If the caller did not hand us one, ask the
            # firmware to describe itself (DESC) -- that removes the standing risk
            # of a host-side struct definition drifting from the firmware's.
            if format is None:
                self.schemas=self.describe()
                missing=[f for f in features if f not in self.schemas]
                if missing:
                    raise RuntimeError(
                        "DESC did not describe %s. Older firmware without the DESC "
                        "command, or an undescribed sample type (see "
                        "eris_descriptor.h) -- pass an explicit format= instead."
                        % missing)
                format=[self.schemas[f]['construct'] for f in features]
                for f in features:
                    print('  %s: %s' % (f, self.schemas[f]['summary']))

            self._setDformat(features,format)
            print('Eris initialized (protocol %d%s)' % (self.version, ', CRC on' if self._crc is True else ''))

        # Wire type tag -> construct type (kept as a class attribute for callers
        # that used it; the definition lives in protocol.py).
        _DESC_TYPES=DESC_TYPES

        # ------------------------------------------------------------------
        # Requests: send a command, collect its TEXT reply lines
        # ------------------------------------------------------------------
        def _request(self,command,prefix,end=None,timeout=1.0):
            '''Send `command` and return the TEXT lines starting with `prefix`.

            With `end`, keep collecting until a line equal to `end` arrives (it is
            not included); otherwise return after the first matching line. Every
            other packet (data arriving meanwhile, unrelated text) is kept for the
            next read(), so this is safe while streaming. An 'E' packet that
            arrives meanwhile is raised as RuntimeError if nothing matched yet.
            Returns [] on timeout.
            '''
            self.sendCommand(command)
            lines=[]
            other=[]
            error=None
            deadline=time()+timeout
            done=False
            while time()<deadline and not done:
                got=self._readPackets()
                for packet in got:
                    if done:
                        other.append(packet)
                        continue
                    ptype=chr(packet[0]) if packet else ''
                    if ptype=='T':
                        text=packet[1:].decode('ascii','replace').strip()
                        if end is not None and text==end:
                            done=True
                            continue
                        if text.startswith(prefix):
                            lines.append(text)
                            if end is None:
                                done=True
                            continue
                    elif ptype=='E' and error is None:
                        error=packet[1:].decode('ascii','replace').strip()
                    other.append(packet)
                if not got:
                    sleep(0.005)
            self._pending=other+self._pending
            self._lastDone=done
            if not lines and error is not None and not done:
                raise RuntimeError('%s: %s' % (command,error))
            return lines

        @staticmethod
        def _parseVer(line):
            '''"VER proto=2 crc=1 ... fw=<rest>" -> dict (fw keeps its spaces).'''
            body=line[4:] if line.startswith('VER ') else line
            caps={}
            fw=body.find('fw=')
            if fw>=0:
                caps['fw']=body[fw+3:]
                body=body[:fw]
            for kv in body.split():
                k,_,v=kv.partition('=')
                caps[k]=v
            return caps

        def describe(self,timeout=2.0):
            '''Ask the firmware to describe its own wire format (DESC command).

            Returns {feature: {'fields': [(name,tag,role),...],
                               'construct': <Struct>,
                               'summary': 'ax:f32, ay:f32, ...'}}

            The firmware emits the schema through the same code path that emits
            data, so the field order here is exactly the order the D packet
            concatenates. That is what makes it safe to decode with.

            Requires firmware with the DESC command and sample types carrying an
            ERIS_DESCRIBE block (see eriscommon/src/eris_descriptor.h).
            '''
            lines=self._request('DESC','DESC ',end='DESC END',timeout=timeout)
            # _request drops the terminator; it returns [] both for "no reply"
            # and for "no features", so tell them apart by whether DESC END came.
            if not lines and not self._lastDone:
                raise RuntimeError(
                    'No complete DESC response. The firmware may predate the DESC '
                    'command -- pass an explicit format= instead.')
            schemas=dict()
            for line in lines:
                parts=line.split(' ',2)
                if len(parts)<3:
                    continue
                _,feature,body=parts
                if body=='UNDESCRIBED':
                    continue                        # no ERIS_DESCRIBE for that type
                schemas[feature]=parse_desc_body(feature,body)
            return schemas

        def _parseDescBody(self,feature,body):
            '''Parse "timestamp:f32:t,ax:f32,..." into fields + a construct Struct.'''
            return parse_desc_body(feature,body)

        # ------------------------------------------------------------------
        # Protocol 2: parameters, health, help, clock sync
        # ------------------------------------------------------------------
        def _need(self,cap,what):
            if self.version<2:
                raise RuntimeError('%s needs protocol-2 firmware (VER); this board speaks protocol %d'
                                   % (what,self.version))

        def params(self,timeout=1.0):
            '''Runtime parameters the firmware registered (PDESC):
            {name: {'type': 'f32'|'i32'|'bool', 'min', 'max', 'units', 'value'}}'''
            self._need('params','params()')
            out={}
            for line in self._request('PDESC','PDESC ',end='PDESC END',timeout=timeout):
                name,typ,lo,hi,units,value=line[6:].split(':',5)
                conv=float if typ=='f32' else int
                out[name]={'type':typ,'min':conv(lo),'max':conv(hi),'units':units,'value':conv(value)}
            return out

        def set(self,name,value,timeout=1.0):
            '''Set a parameter (SET). Returns the value now in effect; raises
            RuntimeError if the board refused it (unknown name, out of range).'''
            self._need('params','set()')
            if isinstance(value,bool):
                value=int(value)
            r=self._request('SET %s %s' % (name,value),'SET %s ' % name,timeout=timeout)
            if not r:
                raise RuntimeError('SET %s: no reply' % name)
            return self._num(r[0].split(' ',2)[2])

        def get(self,name,timeout=1.0):
            '''Read a parameter (GET).'''
            self._need('params','get()')
            r=self._request('GET %s' % name,'GET %s ' % name,timeout=timeout)
            if not r:
                raise RuntimeError('GET %s: no reply' % name)
            return self._num(r[0].split(' ',2)[2])

        @staticmethod
        def _num(s):
            try:
                return int(s)
            except ValueError:
                return float(s)

        def stats(self,reset=False,timeout=1.0):
            '''Health report (STATS): {name: {key: value}}, e.g.
            stats()['SINE'] -> {'rate': 100.0, 'jitter_ms': 0.12, 'late': 0, 'dropped': 0, 'stack': 1844}
            stats()['sys']  -> {'up_s': 12.3, 'heap': 201344, ...}.
            reset=True starts a new rate window instead (STATS RESET).'''
            self._need('stats','stats()')
            if reset:
                self._request('STATS RESET','STATS RESET',timeout=timeout)
                return {}
            out={}
            for line in self._request('STATS','STATS ',end='STATS END',timeout=timeout):
                parts=line.split()[1:]
                row={}
                for kv in parts[1:]:
                    k,_,v=kv.partition('=')
                    if v.endswith('ms'):
                        k,v=k+'_ms',v[:-2]
                    elif v.endswith('s') and k=='up':
                        k,v='up_s',v[:-1]
                    try:
                        row[k]=self._num(v)
                    except ValueError:
                        row[k]=v
                out[parts[0]]=row
            return out

        def help(self,timeout=1.0):
            '''{'commands': [...], 'features': [...]} from HELP.'''
            self._need('help','help()')
            cmds,feats=[],[]
            for line in self._request('HELP','HELP ',end='HELP END',timeout=timeout):
                words=line.split()[1:]
                if words and words[0]=='S_F':
                    feats+=words[1:]
                else:
                    cmds+=words
            return {'commands':cmds,'features':feats}

        def sync_clock(self,n=20,clock=None,timeout=0.5):
            '''Estimate the board clock against a host clock (TSYNC), NTP-style.

            Sends n probes; each reply carries the board's time (ms since t0). The
            host time halfway between send and receive is paired with it, and the
            probes with the shortest round trips (least queueing) are kept. Over
            repeated calls the samples accumulate, so a line fit gives the drift
            as well as the offset; call it again every few seconds while recording
            to track drift (it is safe while streaming).

            clock: host clock function returning seconds (default time.monotonic;
            pass pylsl.local_clock for LSL timestamps). Changing it resets the fit.
            Returns {'offset_s', 'drift_ppm', 'rtt_ms', 'n'}; then
            board_to_host(t_ms) maps a sample timestamp onto the host clock.
            '''
            self._need('tsync','sync_clock()')
            if clock is not None and clock is not self._clock:
                self._clock=clock
                self._sync=[]
            clock=self._clock
            fresh=[]
            for i in range(n):
                tag='%d' % (len(self._sync)+i)
                t1=clock()
                r=self._request('TSYNC '+tag,'TSYNC %s ' % tag,timeout=timeout)
                t2=clock()
                if r:
                    fresh.append(((t1+t2)/2.0,float(r[0].split()[2])/1000.0,t2-t1))
            if not fresh:
                raise RuntimeError('TSYNC: no replies')
            # Keep the best third of this batch by round trip.
            fresh.sort(key=lambda s: s[2])
            self._sync+=fresh[:max(3,len(fresh)//3)]
            self._sync=self._sync[-600:]
            self._fitClock()
            a,b=self._syncfit
            return {'offset_s':a,'drift_ppm':(1.0/b-1.0)*1e6 if b else 0.0,
                    'rtt_ms':fresh[0][2]*1000.0,'n':len(self._sync)}

        def _fitClock(self):
            pts=self._sync
            bs=[p[1] for p in pts]
            hs=[p[0] for p in pts]
            span=max(bs)-min(bs)
            if span<5.0:
                # Too short to see drift: offset only (median of host - board).
                d=sorted(h-b for h,b in zip(hs,bs))
                self._syncfit=(d[len(d)//2],1.0)
                return
            mb=sum(bs)/len(bs)
            mh=sum(hs)/len(hs)
            sbb=sum((b-mb)**2 for b in bs)
            sbh=sum((b-mb)*(h-mh) for b,h in zip(bs,hs))
            slope=sbh/sbb
            self._syncfit=(mh-slope*mb,slope)

        def board_to_host(self,t_ms):
            '''Board timestamp (ms since t0) -> host clock seconds, after sync_clock().'''
            if self._syncfit is None:
                raise RuntimeError('call sync_clock() first')
            a,b=self._syncfit
            return a+b*(t_ms/1000.0)

        def zero_time(self):
            '''Reset the board's t0 (S_TIME). Clears the clock-sync fit, which the
            new time base invalidates.'''
            self.sendCommand('S_TIME')
            self._sync=[]
            self._syncfit=None

        # ------------------------------------------------------------------
        # Decoding
        # ------------------------------------------------------------------
        def _setDformat(self,features,format):
            ''' The full format of a D packet consists of a struct of
            <uint8 len><datatype data> concatenated for as many features
            as established on initialization.
            '''
            dformats=[]
            for i,feature in enumerate(features):
                thisFormat=Struct(
                    "len" / Int8ub,
                    feature / Array(this.len,format[i])
                )
                dformats.append(thisFormat)
            self._Dformat=Sequence(*dformats)

        def emptyPackets(self):
            emptyPackets=dict()
            for packetType in self.packetTypes:
            	emptyPackets[packetType]=[]
            return emptyPackets

        def _clearLastPackets(self):
            self._lastPackets=self.emptyPackets()

        def parseD(self,decodedPacket):
            ''' Parse data from a D packet
            a D packet contains data with format defined in self._Dformat
            use that to parse.
            '''
            # An empty D body means the firmware streamed with no features
            # registered (e.g. S_F not applied / name mismatch) or a start/stop
            # race. Don't let it crash the read loop -- return empty per feature.
            if not decodedPacket:
                return {feature: [] for feature in self.features}
            content=self._Dformat.parse(decodedPacket)
            out=dict()
            for i,feature in enumerate(self.features):
                out[feature]=content[i][feature]
            return out

        def parseT(self,decodedPacket):
            ''' Parse data from a T packet'''
            content=decodedPacket.decode('ascii','replace')
            return content

        def parseE(self,decodedPacket):
            ''' Parse data from an E packet'''
            content=decodedPacket.decode('ascii','replace')
            return content


        def start(self):
            '''
            start()
            Start streaming with Eris
            '''
            self.sendCommand('S_ON')

        def stop(self):
            '''
            stop()
            Stop streaming with Eris
            '''
            self.sendCommand('S_OFF')
            sleep(0.1)
            self.port.close()

        def sendCommand(self,command):
            cmd=''.join([command,'\n'])
            self.port.write(str.encode(cmd))
            self.port.flush()

        def _discard_input(self):
            # Boot-time ASCII (bootDefaults) has no 0x00, so whatever arrived
            # sits in self.buffer as one long "incomplete packet": drop it too,
            # or it gets glued onto the front of the next real packet.
            self._readPackets()
            self._pending=[]
            self.buffer=b''

        def _checkCrc(self,packet):
            '''Strip / verify the trailing CRC. Returns the packet or None.'''
            if self._crc is False or len(packet)<1:
                return packet
            ok=len(packet)>=3 and crc16(packet[:-2])==struct.unpack('<H',packet[-2:])[0]
            if ok:
                return packet[:-2]
            if self._crc=='auto':
                return packet
            self.crc_errors+=1
            return None

        def _readPackets(self):
            ''' Read the port; return newly decoded packets (CRC checked).'''
            if not self.port.in_waiting:
                return []
            a=self.port.read(self.port.in_waiting)
            self.buffer=self.buffer+a
            packets=self.buffer.split(b'\0') #Split by packet end char
            self.buffer=packets[-1]
            packets=packets[0:-1]
            decoded=[]
            for packet in packets:
                if not packet:
                    continue
                try:
                    d=cobs.decode(packet)
                except Exception as ex:
                    # ASCII text that was still in flight when the board left
                    # ASCII mode ends in "\r\n" and has no 0x00: it lands in
                    # front of the first binary packet. Salvage the packet.
                    d=None
                    nl=packet.rfind(b'\n')
                    if nl>=0:
                        try:
                            d=cobs.decode(packet[nl+1:])
                        except Exception:
                            d=None
                    if d is None:
                        self.decode_errors+=1
                        print('Problem interpreting packet:')
                        print(ex)
                        print(packet)
                        continue
                d=self._checkCrc(d)
                if d:
                    decoded.append(d)
            return decoded

        def _readPort(self):
            ''' Read the serial port and return a fifo list of the packets in the buffer'''
            out=self._pending+self._readPackets()
            self._pending=[]
            return out

        def readOrdered(self):
            ''' Read the packets in the port returning a list of (type, parsed) tuples in arrival order'''
            out=[]
            for d in self._readPort():
                a=chr(d[0])
                if a in self.packetTypes:
                    out.append((a,self.packetFunctions[self.packetTypes.index(a)](d[1:])))
            return out

        def read(self):
            ''' Read the packets in the port returning a dictionary with the processed data'''
            data=self.read_raw()
            for typeIdx,packetType in enumerate(self.packetTypes):
                for i,d in enumerate(data[packetType]):
                    data[packetType][i]=self.packetFunctions[typeIdx](d)

            return data

        def read_raw(self):
            ''' Read the packets in the port returning a dictionary with a list
            of raw data packets for each packet type'''
            decoded=self._readPort()
            data=self.emptyPackets()
            for d in decoded:
                a=chr(d[0])
                if a in data:
                    data[a].append(d[1:])
            return data

        def _readString(self):
            #Read whatever is in in serial as string and clear the buffer
            a=self.port.read(self.port.in_waiting)
            self.buffer=self.buffer+a
            packets=self.buffer.split(b'\0')
            self.buffer=b''
            return packets[-1]

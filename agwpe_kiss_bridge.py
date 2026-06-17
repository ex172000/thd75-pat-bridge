#!/usr/bin/env python3
"""
AGWPE ↔ KISS bridge for TH-D75 with proper AX.25 I-frame handling.
Opens TH-D75 USB serial with DTR=True, exposes AGWPE on 127.0.0.1:8000.
"""
import socket, struct, serial, threading, time, sys

SERIAL_PORT = '/dev/cu.usbmodem101'
BAUD        = 9600
AGWPE_PORT  = 8000
MYCALL      = b'KO6NVG'

# ── AGWPE ─────────────────────────────────────────────────────────────────────
HDR_FMT  = '<4s c B B B 10s 10s I 4s'
HDR_SIZE = struct.calcsize(HDR_FMT)
assert HDR_SIZE == 36

def agwpe_pack(kind, call_from=b'', call_to=b'', pid=0xF0, data=b'', port=0):
    hdr = struct.pack(HDR_FMT,
        bytes([port,0,0,0]), kind, 0, pid, 0,
        call_from[:10].ljust(10,b'\x00'),
        call_to[:10].ljust(10,b'\x00'),
        len(data), b'\x00'*4)
    return hdr + data

def agwpe_recv(sock):
    hdr = b''
    while len(hdr) < HDR_SIZE:
        c = sock.recv(HDR_SIZE - len(hdr))
        if not c: return None
        hdr += c
    port_b,kind,_,pid,_,cf,ct,dlen,_ = struct.unpack(HDR_FMT, hdr)
    data = b''
    while len(data) < dlen:
        c = sock.recv(dlen - len(data))
        if not c: return None
        data += c
    return {'port':port_b[0],'kind':kind,'pid':pid,
            'from':cf.rstrip(b'\x00'),'to':ct.rstrip(b'\x00'),'data':data}

# ── AX.25 ─────────────────────────────────────────────────────────────────────
def ax25_enc(callssid, last=False, command=False):
    if isinstance(callssid, bytes): callssid = callssid.decode()
    parts = callssid.upper().split('-')
    call  = parts[0].ljust(6)
    ssid  = int(parts[1]) if len(parts)>1 else 0
    enc   = bytes([ord(c)<<1 for c in call])
    f = ((ssid&0xF)<<1)|0x60
    if last:    f |= 0x01
    if command: f |= 0x80
    return enc + bytes([f])

def ax25_dec(b7):
    call = ''.join(chr(b>>1) for b in b7[:6]).strip()
    ssid = (b7[6]>>1)&0xF
    last = bool(b7[6]&0x01)
    return (f'{call}-{ssid}' if ssid else call).encode(), last

def parse_ax25(frame):
    if len(frame)<15: return None
    dst,_ = ax25_dec(frame[0:7])
    src,last = ax25_dec(frame[7:14])
    idx=14
    while not last and idx+7<=len(frame):
        _,last = ax25_dec(frame[idx:idx+7]); idx+=7
    ctrl = frame[idx]  if idx<len(frame) else 0
    pid  = frame[idx+1] if idx+1<len(frame) else 0xF0
    info = frame[idx+2:] if idx+2<len(frame) else b''
    return {'dst':dst,'src':src,'ctrl':ctrl,'pid':pid,'info':info}

def kiss_esc(data):
    o=bytearray()
    for b in data:
        if   b==0xC0: o+=b'\xdb\xdc'
        elif b==0xDB: o+=b'\xdb\xdd'
        else: o.append(b)
    return bytes(o)

def kiss_unesc(data):
    o=bytearray(); i=0
    while i<len(data):
        if data[i]==0xDB and i+1<len(data):
            if   data[i+1]==0xDC: o.append(0xC0); i+=2; continue
            elif data[i+1]==0xDD: o.append(0xDB); i+=2; continue
        o.append(data[i]); i+=1
    return bytes(o)

def kiss_tx(ser, ax25):
    ser.write(b'\xc0\x00' + kiss_esc(ax25) + b'\xc0')

# ── Session ───────────────────────────────────────────────────────────────────
class Session:
    def __init__(self, sock, ser):
        self.sock      = sock
        self.ser       = ser
        self.connected = False
        self.remote    = None
        self.src       = MYCALL
        self.vr        = 0   # receive sequence V(R)
        self.vs        = 0   # send sequence V(S)
        self.remote_nr = 0   # remote's acknowledged N(R)
        self.kiss_buf  = b''
        self.running   = True
        self.lock      = threading.Lock()

    # ── send to PAT ──────────────────────────────────────────────────────────
    def to_pat(self, kind, call_from=b'', call_to=b'', pid=0xF0, data=b''):
        try:
            with self.lock:
                self.sock.sendall(agwpe_pack(kind, call_from, call_to, pid, data))
        except:
            self.running = False

    # ── send AX.25 frames to radio ───────────────────────────────────────────
    def tx_rr(self, f=0):
        if not self.remote: return
        ctrl = 0x01|(self.vr<<5)|(f<<4)
        kiss_tx(self.ser,
            ax25_enc(self.remote) + ax25_enc(self.src,last=True) + bytes([ctrl]))

    def tx_disc(self):
        if not self.remote: return
        kiss_tx(self.ser,
            ax25_enc(self.remote,command=True) + ax25_enc(self.src,last=True) + b'\x43')
        print(f'→ DISC {self.src.decode()}→{self.remote.decode()}', flush=True)

    def tx_sabm(self):
        kiss_tx(self.ser,
            ax25_enc(self.remote,command=True) + ax25_enc(self.src,last=True) + b'\x3f')
        print(f'→ SABM {self.src.decode()}→{self.remote.decode()}', flush=True)

    def tx_iframe(self, info, pid=0xF0):
        ctrl = (self.vs<<1)|(self.vr<<5)  # N(S), P=0, N(R)
        frame = ax25_enc(self.remote,command=True) + \
                ax25_enc(self.src,last=True) + bytes([ctrl,pid]) + info
        kiss_tx(self.ser, frame)
        self.vs = (self.vs+1)%8
        print(f'→ I-frame N(S)={self.vs-1} len={len(info)}', flush=True)

    # ── handle PAT AGWPE messages ─────────────────────────────────────────────
    def on_agwpe(self, msg):
        k = msg['kind']
        print(f'← PAT {k} from={msg["from"]} to={msg["to"]} len={len(msg["data"])}', flush=True)

        if k in (b'P', b'R'):
            self.to_pat(b'R', data=b'\xd0\x07\x00\x00\x01\x00\x00\x00')
        elif k == b'G':
            self.to_pat(b'G', data=b'1;TH-D75;1200;0;0;0;Packet;1200\x00')
        elif k == b'g':
            self.to_pat(b'g', data=b'TH-D75;1200;0;0;0;Packet;1200\x00')
        elif k == b'X':
            self.src = msg['from'] or MYCALL
            self.to_pat(b'X', call_from=self.src, data=b'\x01')
        elif k == b'x':
            pass
        elif k == b'C':
            self.remote = msg['to']
            self.src    = msg['from'] or self.src
            self.vr = self.vs = self.remote_nr = 0
            self.connected = False
            self.tx_sabm()
        elif k == b'd':
            self.tx_disc()
            self.connected = False
        elif k == b'D' and self.connected:
            self.tx_iframe(msg['data'], msg['pid'])
        elif k == b'U':
            dst = msg['to'] or b'CQ'
            ui = ax25_enc(dst,command=True) + ax25_enc(msg['from'] or self.src,last=True) + \
                 b'\x03' + bytes([msg['pid']]) + msg['data']
            kiss_tx(self.ser, ui)
        elif k == b'Y':  # outstanding frames for connection (query+response both use 'Y')
            outstanding = (self.vs - self.remote_nr) % 8
            self.to_pat(b'Y', call_from=msg['from'], call_to=msg['to'],
                        data=struct.pack('<I', outstanding))
        elif k == b'y':  # outstanding frames for port
            self.to_pat(b'y', data=b'\x00\x00\x00\x00')

    # ── process incoming KISS frames from radio ───────────────────────────────
    def on_kiss(self):
        self.kiss_buf += self.ser.read(self.ser.in_waiting or 0)
        while True:
            s = self.kiss_buf.find(b'\xc0')
            if s<0: break
            e = self.kiss_buf.find(b'\xc0', s+1)
            if e<0: break
            raw = self.kiss_buf[s+1:e]
            self.kiss_buf = self.kiss_buf[e:]
            if not raw: continue
            if raw[0]&0x0F != 0: continue  # not data frame

            ax25 = kiss_unesc(raw[1:])
            p = parse_ax25(ax25)
            if not p: continue

            ctrl = p['ctrl']
            src  = p['src']
            print(f'← RADIO {src.decode()}→{p["dst"].decode()} ctrl=0x{ctrl:02x}', flush=True)

            # I-frame: bit 0 = 0
            if not (ctrl & 0x01):
                ns = (ctrl>>1) & 0x07
                pf = (ctrl>>4) & 0x01
                self.remote_nr = (ctrl>>5) & 0x07

                if not self.connected:
                    self.connected = True
                    self.remote = src
                    self.vr = 0
                    print(f'✓ Connected (I-frame) to {src.decode()}', flush=True)
                    self.to_pat(b'C', call_from=self.remote, call_to=self.src,
                                data=b'*** CONNECTED With ' + self.remote + b'\r')

                if ns == self.vr:
                    self.vr = (self.vr+1)%8
                    self.to_pat(b'D', call_from=src, call_to=p['dst'],
                                pid=p['pid'], data=p['info'])
                    self.tx_rr(f=pf)
                else:
                    # send REJ
                    ctrl_rej = 0x09|(self.vr<<5)
                    kiss_tx(self.ser,
                        ax25_enc(src) + ax25_enc(self.src,last=True) + bytes([ctrl_rej]))

            # S-frame: bits 0,1 = 01
            elif (ctrl & 0x03) == 0x01:
                stype = (ctrl>>2)&0x03
                pf    = (ctrl>>4)&0x01
                nr    = (ctrl>>5)&0x07
                if stype == 0:  # RR
                    self.remote_nr = nr
                    if not self.connected:
                        self.connected = True
                        self.remote = src
                        self.vr = 0
                        print(f'✓ Connected (RR) to {src.decode()}', flush=True)
                        self.to_pat(b'C', call_from=self.remote, call_to=self.src,
                                    data=b'*** CONNECTED With ' + self.remote + b'\r')
                    if pf:
                        self.tx_rr(f=1)

            # U-frame: bits 0,1 = 11
            else:
                masked = ctrl & 0xEF
                if masked == 0x63:  # UA
                    if not self.connected:
                        self.connected = True
                        self.remote = src
                        self.vr = self.vs = 0
                        print(f'✓ Connected (UA) to {src.decode()}', flush=True)
                        self.to_pat(b'C', call_from=self.remote, call_to=self.src,
                                    data=b'*** CONNECTED With ' + self.remote + b'\r')
                elif masked == 0x0F:  # DM
                    print('DM - refused/disconnected', flush=True)
                    self.connected = False
                    self.to_pat(b'd', call_from=self.src, call_to=self.remote or b'')
                elif masked == 0x43:  # DISC
                    ua = ax25_enc(src) + ax25_enc(self.src,last=True) + b'\x63'
                    kiss_tx(self.ser, ua)
                    self.connected = False
                    self.to_pat(b'd', call_from=self.src, call_to=src)
                elif not (ctrl & 0x01):  # UI
                    self.to_pat(b'U', call_from=src, call_to=p['dst'],
                                pid=p['pid'], data=p['info'])

    # ── run ───────────────────────────────────────────────────────────────────
    def serial_reader(self):
        while self.running:
            try: self.on_kiss()
            except Exception as e: print(f'serial err: {e}', flush=True)
            time.sleep(0.02)

    def run(self):
        t = threading.Thread(target=self.serial_reader, daemon=True)
        t.start()
        self.sock.settimeout(None)
        try:
            while self.running:
                msg = agwpe_recv(self.sock)
                if msg is None: break
                self.on_agwpe(msg)
        except Exception as e:
            print(f'session err: {e}', flush=True)
        finally:
            self.running = False
            print('Session ended', flush=True)

# ── main ──────────────────────────────────────────────────────────────────────
def main():
    print(f'Opening {SERIAL_PORT}...', flush=True)
    ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0)
    ser.dtr = True; ser.rts = True
    print('Serial OK, DTR=True', flush=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', AGWPE_PORT))
    srv.listen(1)
    print(f'AGWPE bridge on 127.0.0.1:{AGWPE_PORT}', flush=True)

    try:
        while True:
            conn, addr = srv.accept()
            print(f'PAT connected from {addr}', flush=True)
            Session(conn, ser).run()
            conn.close()
    except KeyboardInterrupt:
        pass
    finally:
        ser.close(); srv.close()

if __name__ == '__main__':
    main()

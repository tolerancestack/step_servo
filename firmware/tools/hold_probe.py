#!/usr/bin/env python3
"""hold_probe.py — headless version of live_hold: enable torque to hold the current
position (or --goal), sample pos/load/speed/status for --secs, report the span and
load-saturation, then drop torque. Quiet hold = small span, no load pinned at +-1000.

  python hold_probe.py PORT ID [--goal POS] [--secs 2.0]
"""
import sys, time, argparse, serial

READ, WRITE = 0x02, 0x03
R_TORQUE, R_GOAL, R_POS = 40, 42, 56

def sm_dec(v, b): return -(v & ((1 << b) - 1)) if v & (1 << b) else v
def sm_enc(v, b): return ((-v) | (1 << b)) if v < 0 else v

class Bus:
    def __init__(self, port, baud): self.s = serial.Serial(port, baud, timeout=0.02)
    def _pkt(self, sid, inst, p=b""):
        body = bytes([sid, len(p)+2, inst]) + bytes(p)
        return b"\xff\xff"+body+bytes([(~sum(body)) & 0xFF])
    def xfer(self, sid, inst, p=b"", to=0.04):
        pkt = self._pkt(sid, inst, p); self.s.reset_input_buffer(); self.s.write(pkt); self.s.flush()
        buf=b""; t0=time.time()
        while time.time()-t0<to:
            buf+=self.s.read(64)
            if buf.startswith(pkt): buf=buf[len(pkt):]
            i=buf.find(b"\xff\xff")
            if i>=0 and len(buf)>=i+4:
                ln=buf[i+3]
                if len(buf)>=i+4+ln:
                    fr=buf[i+2:i+4+ln]
                    if ((~sum(fr[:-1]))&0xFF)!=fr[-1]: return None
                    return fr[0],fr[2],bytes(fr[3:-1])
        return None
    def read(self,sid,addr,n):
        r=self.xfer(sid,READ,bytes([addr,n])); return r[2] if r else None
    def write(self,sid,addr,d): self.xfer(sid,WRITE,bytes([addr])+bytes(d))
    def u16(self,sid,addr):
        d=self.read(sid,addr,2); return (d[0]|d[1]<<8) if d else None

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("id",nargs="?",type=int,default=1)
    ap.add_argument("--goal",type=int,default=None); ap.add_argument("--secs",type=float,default=2.0)
    ap.add_argument("--baud",type=int,default=115200)
    ap.add_argument("--dump",action="store_true")
    a=ap.parse_args()
    b=Bus(a.port,a.baud); sid=a.id
    blk=b.read(sid,R_POS,11)
    if blk is None: print("no reply from ID %d on %s"%(sid,a.port)); sys.exit(1)
    pos0=blk[0]|blk[1]<<8
    goal=a.goal if a.goal is not None else pos0
    b.write(sid,R_GOAL,[sm_enc(goal,15)&0xFF, sm_enc(goal,15)>>8 & 0xFF])
    b.write(sid,R_TORQUE,[1])
    print("holding ID %d at goal=%d (started at pos=%d), sampling %.1fs..."%(sid,goal,pos0,a.secs))
    poss=[]; loads=[]; sat=0; n=0; faults=0; t0=time.time(); rows=[]
    try:
        while time.time()-t0<a.secs:
            d=b.read(sid,R_POS,11)
            if not d: continue
            pos=sm_dec(d[0]|d[1]<<8,15); spd=sm_dec(d[2]|d[3]<<8,15)
            load=sm_dec(d[4]|d[5]<<8,10); st=d[9]
            poss.append(pos); loads.append(load); n+=1
            rows.append((time.time()-t0, pos, spd, load, st))
            if abs(load)>=900: sat+=1
            if st & 0x2F: faults+=1
    finally:
        b.write(sid,R_TORQUE,[0])
    if a.dump:
        print("  t      pos  speed  load  st")
        for (t,p,sp,l,st) in rows[::max(1,len(rows)//40)]:
            print("  %5.2f %5d %6d %5d 0x%02X"%(t,p,sp,l,st))
    if n:
        span=max(poss)-min(poss)
        print("samples=%d  pos span=%d counts (%.2f deg)  load |max|=%d  sat(>=900)=%d/%d  fault-samples=%d"
              %(n, span, span*360.0/4096.0, max(abs(l) for l in loads), sat, n, faults))
        quiet = span<=10 and sat==0 and faults==0
        print("VERDICT:", "QUIET HOLD ✓" if quiet else "NOT QUIET ✗")
    print("torque off.")

if __name__=="__main__": main()

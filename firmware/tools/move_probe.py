#!/usr/bin/env python3
"""move_probe.py — command a move and log the trajectory at ~40 Hz. Reports whether
it reached the goal without faulting. Drops torque at the end.

  python move_probe.py PORT ID GOAL [--speed S] [--accel A] [--secs T]
"""
import sys, time, argparse, serial
READ, WRITE = 0x02, 0x03
R_TORQUE, R_ACCEL, R_GOAL, R_SPEED, R_POS = 40, 41, 42, 46, 56
def sm_dec(v,b): return -(v&((1<<b)-1)) if v&(1<<b) else v
def sm_enc(v,b): return ((-v)|(1<<b)) if v<0 else v
class Bus:
    def __init__(s,p,b): s.s=serial.Serial(p,b,timeout=0.02)
    def _pkt(s,i,inst,p=b""):
        body=bytes([i,len(p)+2,inst])+bytes(p); return b"\xff\xff"+body+bytes([(~sum(body))&0xFF])
    def xfer(s,i,inst,p=b"",to=0.04):
        pkt=s._pkt(i,inst,p); s.s.reset_input_buffer(); s.s.write(pkt); s.s.flush()
        buf=b""; t0=time.time()
        while time.time()-t0<to:
            buf+=s.s.read(64)
            if buf.startswith(pkt): buf=buf[len(pkt):]
            j=buf.find(b"\xff\xff")
            if j>=0 and len(buf)>=j+4:
                ln=buf[j+3]
                if len(buf)>=j+4+ln:
                    fr=buf[j+2:j+4+ln]
                    if ((~sum(fr[:-1]))&0xFF)!=fr[-1]: return None
                    return fr[0],fr[2],bytes(fr[3:-1])
        return None
    def read(s,i,a,n):
        r=s.xfer(i,READ,bytes([a,n])); return r[2] if r else None
    def write(s,i,a,d): s.xfer(i,WRITE,bytes([a])+bytes(d))
    def w16(s,i,a,v): s.write(i,a,[v&0xFF,v>>8&0xFF])
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("id",type=int); ap.add_argument("goal",type=int)
    ap.add_argument("--speed",type=int,default=0); ap.add_argument("--accel",type=int,default=0)
    ap.add_argument("--secs",type=float,default=2.0); ap.add_argument("--baud",type=int,default=115200)
    a=ap.parse_args()
    b=Bus(a.port,a.baud); sid=a.id
    blk=b.read(sid,R_POS,11)
    if not blk: print("no reply"); sys.exit(1)
    p0=blk[0]|blk[1]<<8
    if a.speed: b.w16(sid,R_SPEED,a.speed)
    if a.accel: b.write(sid,R_ACCEL,[a.accel])
    b.w16(sid,R_GOAL,sm_enc(a.goal,15)); b.write(sid,R_TORQUE,[1])
    print("move ID %d: %d -> %d (speed=%d accel=%d)"%(sid,p0,a.goal,a.speed,a.accel))
    print("  t     pos  speed load  st")
    rows=[]; fault=0; t0=time.time()
    while time.time()-t0<a.secs:
        d=b.read(sid,R_POS,11)
        if not d: continue
        pos=sm_dec(d[0]|d[1]<<8,15); spd=sm_dec(d[2]|d[3]<<8,15); load=sm_dec(d[4]|d[5]<<8,10); st=d[9]
        rows.append((time.time()-t0,pos,spd,load,st))
        if st&0x2F: fault+=1
    for (t,pos,spd,load,st) in rows[::max(1,len(rows)//30)]:
        print("  %5.2f %5d %6d %5d 0x%02X"%(t,pos,spd,load,st))
    final=rows[-1][1]; err=abs(final-a.goal) if a.goal<4096 else min(abs(final-a.goal),4096-abs(final-a.goal))
    print("final pos=%d goal=%d err=%d counts  fault-samples=%d/%d"%(final,a.goal,err,fault,len(rows)))
    print("VERDICT:", "REACHED ✓" if err<15 and fault==0 else "FAILED ✗")
    b.write(sid,R_TORQUE,[0]); print("torque off.")
if __name__=="__main__": main()

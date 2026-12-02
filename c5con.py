# C5 console: open without passing through RTS=1/DTR=0 (USB-Serial-JTAG chip reset).
# Linux raises DTR+RTS on open; drop RTS first, then DTR.
import serial,sys,time
port=sys.argv[1]; out=open(sys.argv[2],'ab'); seq=sys.argv[3:]
s=serial.Serial(); s.port=port; s.baudrate=115200; s.timeout=0.1; s.dtr=True; s.rts=False
s.open(); s.dtr=False
out.write(f"\n# open {time.strftime('%H:%M:%S')}\n".encode())
def rd(d):
    t=time.time()
    while time.time()-t<d:
        b=s.read(4096)
        if b: out.write(b); out.flush()
for item in seq:
    k,d=item.split(':',1)
    if k:
        out.write(f"\n>>> {k}\n".encode()); s.write(k.encode())
    rd(float(d))

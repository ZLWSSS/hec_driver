import socket,select,struct,time,os,sys,json
with open('config/config.json') as f:
    cfg=json.load(f)
sign=cfg['drive_sign']
def sub(ip,port):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    s.bind(('',port))
    s.setsockopt(socket.IPPROTO_IP,socket.IP_ADD_MEMBERSHIP,socket.inet_aton(ip)+socket.inet_aton('0.0.0.0'))
    return s
p=sub('239.255.76.68',17668)
f=sub('239.255.76.67',7667)
j=os.open('/dev/input/js0',os.O_RDONLY|os.O_NONBLOCK)
axes=[0]*16
buttons=[0]*32
cmd=None
start=time.monotonic()
while time.monotonic()-start<900:
    for s in select.select([j,p,f],[],[],1)[0]:
        if s==j:
            b=os.read(j,1024)
            if not b:sys.exit()
            for _,v,t,n in struct.iter_unpack('IhBB',b):
                if t&2 and n<16:axes[n]=v
                if t&1 and n<32:buttons[n]=v
            continue
        b,addr=s.recvfrom(2048)
        if b[:4]!=b'LC02':continue
        ch,b=b[8:].split(b'\0',1)
        now=time.monotonic()
        if ch==b'SWERVE_PREVIEW' and len(b)==124:
            seq,arm,l,w,x,y,z,*a=struct.unpack('>qi13d',b[8:])
            cmd=[seq,arm,round(x,5),round(y,5),round(z,5)]+[round(i*57.29578,3) for i in a[:4]]+[round(i,3) for i in a[4:]]
            last=now
        if ch==b'CHASSIS_STATE' and len(b)==72 and cmd and now-last<.055:
            r=struct.unpack('>16i',b[8:])
            print(round(now-start,4),*cmd,*[round(i*360/65536,3) for i in r[:4]],*[round(i*s*1875/2097152/cfg['drive_ratio'],3) for i,s in zip(r[4:8],sign)],*r[8:],axes[1],axes[0],axes[3],buttons[4],buttons[5],buttons[1],sep=',',flush=True)

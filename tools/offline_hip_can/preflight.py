"""Read-only 0x13 ACK fixture. Run on c04e6a6a ELF in emulated RAM only."""
from firmware import Firmware, BASE, locate
from motors import Bench,IDS
from binascii import crc_hqx
import struct,sys,json
from pathlib import Path


def read(f,seq,page):
    packet=struct.pack('<6B20x',165,90,2,seq,0x13,page)
    packet+=struct.pack('<H',crc_hqx(packet,0xffff))
    f.u.mem_write(BASE+0x300,packet)
    tx=len(f.tx)
    n=f.call('ReadHipDiagnostic(',BASE+0x300,f.now,BASE+0x400,BASE+0x600)
    assert len(f.tx)==tx
    ack=bytes(f.u.mem_read(BASE+0x400,24))
    assert ack[:6]==bytes([165,90,0x83,seq,0x13,0])
    assert crc_hqx(ack[:-2],65535)==int.from_bytes(ack[-2:],'little')
    return dict(ms=f.now,seq=seq,page=page,request=packet.hex(' '),ack=ack.hex(' '),
                result=struct.unpack_from('<4h',ack,6),words=struct.unpack_from('<3I',ack,6),
                cli=bytes(f.u.mem_read(BASE+0x600,n)).decode().strip())

if __name__=='__main__':
    folder=Path(sys.argv[1]);f=Firmware(locate(folder)['guard']);b=Bench(f);rows=[]
    for t in range(100,382,2):
        b.step(t)
        if t in [300,340,380]:
            for i in range(4):
                rows.append(read(f,42+len(rows),i))
                rows.append(read(f,42+len(rows),35+i))
    for i in range(4):
        counts=[r['words'][2] for r in rows if r['page']==i]
        assert counts[0]<counts[1]<counts[2]
    (folder/'read_only.json').write_text(json.dumps(rows,indent=2))
    print(rows[:2]);print('24/24 ACK CRC checks passed, no CAN TX from diagnostic calls')

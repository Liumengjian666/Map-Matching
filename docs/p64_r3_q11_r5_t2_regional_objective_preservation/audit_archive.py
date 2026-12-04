"""Read the corridor archive's raw LZMA2 block boundaries without inflating it."""
import argparse
import io
import lzma
import json
import mmap
from pathlib import Path
import struct


def audit(path):
    with path.open("rb") as file:
        with mmap.mmap(file.fileno(),0,access=mmap.ACCESS_READ) as data:
            if data[:6]!=b"7z\xbc\xaf\x27\x1c":
                raise ValueError("expected 7-Zip container")
            next_header=32+struct.unpack_from("<Q",data,12)[0]
            offset=32
            decoded=0
            blocks=0
            resets=[]
            while offset<next_header:
                control=data[offset]
                if control==0:
                    tail=data[offset+1:]
                    filters=[dict(id=lzma.FILTER_LZMA2,dict_size=1<<24)]
                    sentinel=b"bounded member validation"
                    packed=lzma.compress(sentinel,format=lzma.FORMAT_RAW,filters=filters)
                    def check(payload):
                        try:
                            with lzma.LZMAFile(io.BytesIO(payload),format=lzma.FORMAT_RAW,filters=filters) as sample:
                                return "CLEAN_EOF" if sample.read()==sentinel else "EXTRA_OUTPUT"
                        except (EOFError,lzma.LZMAError) as exc:
                            return type(exc).__name__+": "+str(exc)
                    return dict(test_member_only=check(packed),test_member_with_original_trailer=check(packed+tail),
                                archive_bytes=len(data),packed_from=32,packed_to_exclusive=offset+1,
                                raw_decoder_end_marker=offset,decoded_bag_size=decoded,
                                next_header_offset=next_header,trailing_container_bytes=len(data)-offset-1,
                                blocks=blocks,dictionary_resets=resets)
                if control in (1,2):
                    size=int.from_bytes(data[offset+1:offset+3],"big")+1
                    if control==1:
                        resets.append((offset,decoded))
                    decoded+=size
                    offset+=size+3
                elif control>=128:
                    if control>=224:
                        resets.append((offset,decoded))
                    decoded+=((control&31)<<16)+int.from_bytes(data[offset+1:offset+3],"big")+1
                    packed=int.from_bytes(data[offset+3:offset+5],"big")+1
                    offset+=packed+5+(control>=192)
                else:
                    raise ValueError(f"invalid LZMA2 control {control} at offset {offset}")
                blocks+=1
    raise ValueError("separate end marker was not found")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    result=audit(a.archive)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k!="dictionary_resets"}))
    print("LZMA2 dictionary resets:",len(result["dictionary_resets"]))

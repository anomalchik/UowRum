"""Independent decoder for the desktop project format."""
import zlib
import msgpack

def read_uow(path):
    blob=path.read_bytes()
    assert blob[:4]==b"UOW\x01"
    assert int.from_bytes(blob[4:8],"little")==zlib.crc32(blob[8:])
    return msgpack.unpackb(blob[8:],raw=False)

def write_uow(path,document):
    body=msgpack.packb(document,use_bin_type=True)
    path.write_bytes(b"UOW\x01"+zlib.crc32(body).to_bytes(4,"little")+body)

"""Sequential reader of a ROS1 bag stored inside a zip archive, without extracting it.

The lab's public datasets (arvc.umh.es/db) are distributed as one deflated bag per zip (O1: 21.7 GB zip, 55 GB bag).
Unzipping writes 55 GB per sequence to the slow USB disk; parsing the bag records while inflating reads 21 GB once and
writes nothing. No random access: the index section is ignored, messages come in file (= record) order, which for
`rosbag record` bags is time order. Implements the subset of rosbags' AnyReader used by offline.generate_sessions:
`connections`, `start_time`, `messages(connections, start, stop)`, `deserialize(raw, msgtype)`.
Needs rosbags only for deserialisation (its ROS1 Noetic type store; other types are registered from the bag).
"""
import bz2
import collections
import struct
import zipfile

OP_MSG, OP_HEADER, OP_INDEX, OP_CHUNK, OP_CHUNK_INFO, OP_CONN = 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
MAGIC = b"#ROSBAG V2.0\n"

Connection = collections.namedtuple("Connection", "id topic msgtype msgdef md5sum")


def normalize_msgtype(name):
    """ROS1 'pkg/Type' -> rosbags 'pkg/msg/Type'."""
    p = name.split("/")
    return "%s/msg/%s" % (p[0], p[-1]) if len(p) == 2 else name


def parse_fields(buf):
    """ROS1 bag record header / connection header: <uint32 len><name>=<value> ... -> {name: bytes}."""
    out, i, n = {}, 0, len(buf)
    while i + 4 <= n:
        (k,) = struct.unpack_from("<I", buf, i)
        i += 4
        name, _, value = bytes(buf[i:i + k]).partition(b"=")
        out[name.decode()] = value
        i += k
    return out


def _u32(b):
    return struct.unpack("<I", b[:4])[0]


def _decompress(compression, data, size):
    if compression == "none":
        return data
    if compression == "bz2":
        return bz2.decompress(data)
    if compression == "lz4":
        import lz4.frame
        return lz4.frame.decompress(data)
    raise ValueError("unsupported chunk compression %r" % compression)


class _StreamRecords(object):
    """Records of a bag file-like object read strictly forward."""

    def __init__(self, f):
        self.f = f

    def read(self, n):
        parts, left = [], n
        while left > 0:
            b = self.f.read(left)
            if not b:
                break
            parts.append(b)
            left -= len(b)
        return b"".join(parts) if len(parts) != 1 else parts[0]

    def __iter__(self):
        if self.read(len(MAGIC)) != MAGIC:
            raise IOError("not a ROS1 bag v2.0")
        while True:
            b = self.read(4)
            if len(b) < 4:
                return
            h = parse_fields(self.read(_u32(b)))
            dlen = _u32(self.read(4))
            op = h["op"][0]
            data = self.read(dlen)              # index / chunk-info data is small; chunks hold the messages
            if len(data) < dlen:
                raise IOError("truncated bag record (op %d)" % op)
            yield op, h, data


def _chunk_records(buf):
    mv, i, n = memoryview(buf), 0, len(buf)
    while i + 4 <= n:
        (hl,) = struct.unpack_from("<I", mv, i)
        h = parse_fields(mv[i + 4:i + 4 + hl])
        i += 4 + hl
        (dl,) = struct.unpack_from("<I", mv, i)
        i += 4
        yield h["op"][0], h, mv[i:i + dl]
        i += dl


class ZipBagReader(object):
    """ROS1 bag inside a zip (first *.bag member unless `member` is given). Connections and the start time come from
    a short peek at the beginning of the bag (`peek_messages`, ~10 s of a LiDAR + IMU + GNSS bag: every opening
    inflates from the start, so keep it short); connections first seen later are added on the fly."""

    def __init__(self, path, member=None, peek_messages=300):
        self.path = str(path)
        with zipfile.ZipFile(self.path) as z:
            bags = [n for n in z.namelist() if n.endswith(".bag")]
        if not bags and member is None:
            raise IOError("no .bag member in %s" % self.path)
        self.member = member or bags[0]
        self._conns = {}
        self._ts = None
        self.start_time = None
        for _ in self._iter_messages(stop_after=peek_messages):
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    @property
    def connections(self):
        return list(self._conns.values())

    def _add_conn(self, h, data):
        cid = _u32(h["conn"])
        if cid not in self._conns:
            ch = parse_fields(data)
            self._conns[cid] = Connection(cid, h["topic"].decode(), normalize_msgtype(ch["type"].decode()),
                                          ch.get("message_definition", b"").decode(), ch.get("md5sum", b"").decode())

    def _iter_messages(self, stop_after=None):
        """(Connection, t_ns, raw) for every message in file order."""
        n = 0
        with zipfile.ZipFile(self.path) as z, z.open(self.member) as f:
            for op, h, data in _StreamRecords(f):
                if op == OP_CHUNK:
                    recs = _chunk_records(_decompress(h["compression"].decode(), data, _u32(h["size"])))
                elif op in (OP_MSG, OP_CONN):
                    recs = [(op, h, memoryview(data))]
                else:
                    continue
                for rop, rh, rdata in recs:
                    if rop == OP_CONN:
                        self._add_conn(rh, rdata)
                    elif rop == OP_MSG:
                        sec, nsec = struct.unpack("<II", rh["time"])
                        t = sec * 1000000000 + nsec
                        if self.start_time is None:
                            self.start_time = t
                        yield self._conns[_u32(rh["conn"])], t, rdata
                        n += 1
                        if stop_after is not None and n >= stop_after:
                            return

    def messages(self, connections=None, start=None, stop=None):
        topics = None if connections is None else {c.topic for c in connections}
        for c, t, raw in self._iter_messages():
            if topics is not None and c.topic not in topics:
                continue
            if start is not None and t < start:
                continue
            if stop is not None and t >= stop:
                return
            yield c, t, bytes(raw)

    def deserialize(self, raw, msgtype):
        if self._ts is None:
            from rosbags.typesys import Stores, get_typestore
            self._ts = get_typestore(Stores.ROS1_NOETIC)
        if msgtype not in self._ts.types:
            from rosbags.typesys import get_types_from_msg
            c = next(c for c in self._conns.values() if c.msgtype == msgtype)
            self._ts.register(get_types_from_msg(c.msgdef, msgtype))
        return self._ts.deserialize_ros1(raw, msgtype)

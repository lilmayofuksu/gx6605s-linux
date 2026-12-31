"""TKGS (Türksat Kanal Güncelleme Sistemi) channel-list decoder.

  py -3.10 tkgs.py capture.ts      transport stream with PID 0x1FF5
  py -3.10 tkgs.py blob.bin        the table's payload, already joined

Prints the channel list and writes it to tkgs_channels.csv.

The format was reverse-engineered from the Türksat 42E broadcast (Dec 2026);
no specification was used. Numbers are big-endian, strings are ISO 8859-9.

Transport: PID 0x1FF5 (PMT stream_type 0x05, descriptor 0x98 "TKGS" 0x80)
carries private long sections with table_id 0xA7, extension 0, CRC-32/MPEG and
up to 4093 bytes. The payloads of sections 0..last, joined, are the blob below.
The inserter resets the continuity counter at every carousel cycle (~3.6 s), so
CC checkers flag this PID.

  blob         u16 size, descriptors    list name (0x90), 1 byte (0x91)
               u24 size, satellite...
               u24 size, list...
               u16 size, descriptors    categories (0x92)
               u16 0                    an empty loop
  satellite    u8 size, descriptors     name and orbital position (0xA0)
               u24 size, transponder...
  transponder  u8 size, descriptors     DVB satellite delivery system (0x43)
               record 0x42...           the services, in parts when there are many
               u16 size, then per service: u16 channel number, record 0x02
  list         u12 size, descriptors    name (0x93), one 0x94 per entry
  record       u8 type, u12 size, payload, CRC-32/MPEG over all of it

"u12" is a 16-bit field whose top four bits are flags. The payloads of the two
record types are described at read_services() and read_pmt(), the descriptors
where they are decoded.
"""
import csv
import sys
from dataclasses import dataclass, field
from typing import Iterator, NamedTuple

TKGS_PID = 0x1FF5
TKGS_TABLE_ID = 0xA7
TS_PACKET_SIZE = 188
CSV_FILE = 'tkgs_channels.csv'

# descriptor tags
DELIVERY = 0x43         # DVB satellite_delivery_system_descriptor
SERVICE = 0x48          # DVB service_descriptor
TABLE_NAME = 0x90
TABLE_VERSION = 0x91    # a guess: one byte, 17 in the Dec 2026 list
CATEGORY = 0x92
LIST_NAME = 0x93
LIST_ENTRY = 0x94
SERVICE_INFO = 0x95
SATELLITE = 0xA0

# record types
SERVICES_RECORD = 0x42
PMT_RECORD = 0x02

SERVICE_TYPES = {
    0x01: 'TV',
    0x02: 'radio',
    0x0A: 'radio(AAC)',
    0x0C: 'data',
    0x16: 'TV(AVC SD)',
    0x19: 'TV(AVC HD)',
    0x1F: 'TV(HEVC)',
}

# PMT stream types
VIDEO = {0x01: 'mpg1v', 0x02: 'mpg2v', 0x1B: 'h264', 0x24: 'hevc'}
AUDIO = {0x03: 'mp1a', 0x04: 'mp2a', 0x0F: 'aac', 0x11: 'latm', 0x81: 'ac3', 0x87: 'eac3'}
OTHER = {0x05: 'sect', 0x06: 'pes', 0x86: 'scte35'}
STREAM_TYPES = VIDEO | AUDIO | OTHER

POLARISATIONS = 'HVLR'
MODULATIONS = ('auto', 'QPSK', '8PSK', '16QAM')
CODE_RATES = {0: '?', 1: '1/2', 2: '2/3', 3: '3/4', 4: '5/6', 5: '7/8', 6: '8/9',
              7: '3/5', 8: '4/5', 9: '9/10', 15: '-'}


# ---- the channel list -------------------------------------------------------

@dataclass
class Carrier:
    """Tuning parameters, from a satellite_delivery_system_descriptor."""
    frequency: float        # MHz
    polarisation: str
    symbol_rate: float      # MS/s
    code_rate: str
    is_s2: bool
    modulation: str

    @classmethod
    def parse(cls, data: bytes) -> 'Carrier':
        # frequency and symbol rate are BCD: 8 digits of 10 kHz, 7 of 100 S/s
        flags = data[6]
        return cls(frequency=int(data[0:4].hex()) / 100,
                   polarisation=POLARISATIONS[flags >> 5 & 3],
                   symbol_rate=int(data[7:11].hex()[:7]) / 10000,
                   code_rate=CODE_RATES[data[10] & 0x0F],
                   is_s2=bool(flags & 0x04),
                   modulation=MODULATIONS[flags & 3])

    def __str__(self) -> str:
        parts = [f'{self.frequency:g}', self.polarisation, f'{self.symbol_rate:g}',
                 self.code_rate, 'S2' if self.is_s2 else 'S']
        if self.modulation != 'auto':
            parts.append(self.modulation)
        return ' '.join(parts)


@dataclass
class Stream:
    """An elementary stream of a service."""
    type: int
    pid: int

    def __str__(self) -> str:
        return f'{STREAM_TYPES.get(self.type, hex(self.type))}:{self.pid:#x}'


@dataclass
class Service:
    id: int
    name: str = ''
    provider: str = ''
    type: int = 0
    language: str = ''
    category: int | None = None         # id, see ChannelTable.categories
    number: int = 0                     # the channel number
    pcr_pid: int = 0
    streams: list[Stream] = field(default_factory=list)

    @property
    def type_name(self) -> str:
        return SERVICE_TYPES.get(self.type, hex(self.type))

    @property
    def video(self) -> list[Stream]:
        return [s for s in self.streams if s.type in VIDEO]

    @property
    def audio(self) -> list[Stream]:
        return [s for s in self.streams if s.type in AUDIO]

    @property
    def other(self) -> list[Stream]:
        return [s for s in self.streams if s.type not in VIDEO and s.type not in AUDIO]


@dataclass
class Transponder:
    carrier: Carrier
    services: dict[int, Service] = field(default_factory=dict)      # by service id


@dataclass
class Satellite:
    name: str = '?'
    transponders: list[Transponder] = field(default_factory=list)


@dataclass
class ChannelOrder:
    """A named list ("HD", "SD") that puts channels at other positions."""
    name: str = ''
    positions: dict[int, int] = field(default_factory=dict)         # by channel number


@dataclass
class ChannelTable:
    name: str = '?'
    version: int | None = None
    satellites: list[Satellite] = field(default_factory=list)
    orders: list[ChannelOrder] = field(default_factory=list)
    categories: dict[int, str] = field(default_factory=dict)        # names by id

    @property
    def transponders(self) -> list[Transponder]:
        return [t for satellite in self.satellites for t in satellite.transponders]


# ---- reading bytes ----------------------------------------------------------

class Reader:
    """A cursor over bytes. Reading past the end raises ValueError."""

    def __init__(self, data: bytes):
        self.data = data
        self.pos = 0

    def __bool__(self) -> bool:
        """True while there is something left to read."""
        return self.pos < len(self.data)

    def peek(self) -> int | None:
        """The next byte, without moving on."""
        return self.data[self.pos] if self else None

    def take(self, size: int) -> bytes:
        end = self.pos + size
        if end > len(self.data):
            raise ValueError(f'{size} bytes wanted at {self.pos:#x} of {len(self.data):#x}')
        chunk = self.data[self.pos:end]
        self.pos = end
        return chunk

    def skip(self, size: int) -> None:
        self.take(size)

    def uint(self, size: int) -> int:
        return int.from_bytes(self.take(size), 'big')

    def uint12(self) -> int:
        return self.uint(2) & 0x0FFF

    def pid(self) -> int:
        return self.uint(2) & 0x1FFF

    def block(self, size: int) -> 'Reader':
        """The next size bytes, as a reader of their own."""
        return Reader(self.take(size))

    def text(self) -> str:
        """A string after its u8 length; a DVB character-set byte is dropped."""
        raw = self.take(self.uint(1))
        if raw and raw[0] < 0x20:
            raw = raw[1:]
        return raw.decode('iso8859-9', 'replace')

    def descriptors(self) -> Iterator[tuple[int, 'Reader']]:
        """Everything left, as (tag, contents) of each descriptor."""
        while self:
            tag = self.uint(1)
            yield tag, self.block(self.uint(1))


def crc32_mpeg(data: bytes) -> int:
    """CRC-32/MPEG-2; 0 over data that ends with its own CRC."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte << 24
        for _ in range(8):
            crc = (crc << 1) ^ (0x04C11DB7 if crc & 0x80000000 else 0)
            crc &= 0xFFFFFFFF
    return crc


# ---- parsing the table ------------------------------------------------------

def read_record(r: Reader, expected_type: int) -> Reader:
    """Check a record's type and CRC; return its payload."""
    start = r.pos
    record_type = r.uint(1)
    r.skip(r.uint12())
    record = bytearray(r.data[start:r.pos])
    if record_type == SERVICES_RECORD:
        record[7] = 0       # last_part: filled in after the CRC was computed
    if record_type != expected_type or crc32_mpeg(record) != 0:
        raise ValueError(f'bad record at {start:#x}: type {record_type:#x}, '
                         f'expected {expected_type:#x}')
    return Reader(r.data[start + 3:r.pos - 4])


def read_services(record: Reader) -> Iterator[Service]:
    """Record 0x42: u16 transponder index, u8 1, u8 part, u8 last_part, 3 zero
    bytes; then per service u16 id, u8 0, u12 size, descriptors."""
    record.skip(8)
    while record:
        service = Service(id=record.uint(2))
        record.skip(1)
        for tag, data in record.block(record.uint12()).descriptors():
            if tag == SERVICE:
                service.type = data.uint(1)
                service.provider = data.text()
                service.name = data.text()
            elif tag == SERVICE_INFO:       # u24 index << 4, language, category
                data.skip(3)
                service.language = data.take(3).decode('latin-1')
                if data:
                    service.category = data.uint(2)
        yield service


def read_pmt(record: Reader, services: dict[int, Service], number: int) -> None:
    """Record 0x02, a copy of a service's PMT: u16 service id, 3 bytes (1, 0, 0),
    PCR PID, u12 size, descriptors; then per stream u8 type, PID, u12 size,
    descriptors. Completes the service with it."""
    service_id = record.uint(2)
    service = services.setdefault(service_id, Service(service_id))
    service.number = number
    record.skip(3)
    service.pcr_pid = record.pid()
    record.skip(record.uint12())
    service.streams = []
    while record:
        service.streams.append(Stream(type=record.uint(1), pid=record.pid()))
        record.skip(record.uint12())


def read_transponder(r: Reader) -> Transponder:
    descriptors = dict(r.block(r.uint(1)).descriptors())
    transponder = Transponder(Carrier.parse(descriptors[DELIVERY].data))
    while r.peek() == SERVICES_RECORD:
        for service in read_services(read_record(r, SERVICES_RECORD)):
            transponder.services[service.id] = service
    pmts = r.block(r.uint(2))
    while pmts:
        number = pmts.uint(2)
        read_pmt(read_record(pmts, PMT_RECORD), transponder.services, number)
    return transponder


def read_satellite(r: Reader) -> Satellite:
    satellite = Satellite()
    for tag, data in r.block(r.uint(1)).descriptors():
        if tag == SATELLITE:                # 3 zero bytes, name, BCD position, 0x80 = east
            data.skip(3)
            satellite.name = data.text()
    transponders = r.block(r.uint(3))
    while transponders:
        satellite.transponders.append(read_transponder(transponders))
    return satellite


def read_order(r: Reader) -> ChannelOrder:
    order = ChannelOrder()
    for tag, data in r.block(r.uint12()).descriptors():
        if tag == LIST_NAME:                # language, name
            data.skip(3)
            order.name = data.text()
        elif tag == LIST_ENTRY:             # position, channel number
            position, number = data.uint(2), data.uint(2)
            order.positions[number] = position
    return order


def parse_table(blob: bytes) -> ChannelTable:
    r = Reader(blob)
    table = ChannelTable()

    for tag, data in r.block(r.uint(2)).descriptors():
        if tag == TABLE_NAME:               # language, name
            data.skip(3)
            table.name = data.text()
        elif tag == TABLE_VERSION:
            table.version = data.uint(1)

    satellites = r.block(r.uint(3))
    while satellites:
        table.satellites.append(read_satellite(satellites))

    orders = r.block(r.uint(3))
    while orders:
        table.orders.append(read_order(orders))

    for tag, data in r.block(r.uint(2)).descriptors():
        if tag == CATEGORY:                 # id, language, name
            category = data.uint(2)
            data.skip(3)
            table.categories[category] = data.text()
    return table


# ---- the transport stream ---------------------------------------------------

@dataclass
class Section:
    version: int
    number: int
    last_number: int
    payload: bytes

    @classmethod
    def parse(cls, data: bytes) -> 'Section':
        return cls(version=data[5] >> 1 & 0x1F, number=data[6], last_number=data[7],
                   payload=data[8:-4])


def tkgs_sections(stream: bytes) -> Iterator[Section]:
    """The intact TKGS sections of a transport stream, in order of arrival."""
    pending = None          # the section being collected; None until one starts
    for start in range(0, len(stream) - TS_PACKET_SIZE + 1, TS_PACKET_SIZE):
        packet = stream[start:start + TS_PACKET_SIZE]
        if int.from_bytes(packet[1:3], 'big') & 0x1FFF != TKGS_PID:
            continue
        payload = packet[4:]                # this PID has no adaptation fields
        starts_section = packet[1] & 0x40
        if not starts_section:
            if pending is not None:
                pending += payload
            continue

        # a pointer byte, the end of the pending section, the start of the next
        next_section = 1 + payload[0]
        if pending is not None:
            pending += payload[1:next_section]
            size = 3 + (int.from_bytes(pending[1:3], 'big') & 0x0FFF)
            section = bytes(pending[:size])
            if section[0] == TKGS_TABLE_ID and crc32_mpeg(section) == 0:
                yield Section.parse(section)
        pending = bytearray(payload[next_section:])


def load_blob(path: str) -> bytes:
    """The table's payload, from a transport stream or a .bin saved earlier."""
    with open(path, 'rb') as f:
        data = f.read()
    if path.endswith('.bin'):
        return data

    versions: dict[int, dict[int, Section]] = {}
    for section in tkgs_sections(data):
        versions.setdefault(section.version, {})[section.number] = section
    for version, sections in versions.items():
        count = next(iter(sections.values())).last_number + 1
        if len(sections) == count:
            print(f'# table 0x{TKGS_TABLE_ID:X} version {version}, {count} sections, all CRCs OK')
            return b''.join(sections[n].payload for n in range(count))
    sys.exit('no complete TKGS table in capture')


# ---- output -----------------------------------------------------------------

class Row(NamedTuple):
    """A channel as printed; the fields are the columns of the CSV."""
    ch: int
    name: str
    type: str
    category: str
    transponder: str
    sid: int
    video: str
    audio: str
    other: str
    sd_list_pos: int | str      # '=': at its own number, '': not in the SD list

    def __str__(self) -> str:
        sd_position = '' if self.sd_list_pos == '=' else f'SD-list pos {self.sd_list_pos}'
        return (f'{self.ch:5d}  {self.name:28.28s} {self.type:11s} {self.category:13s} '
                f'{self.transponder:22s} sid {self.sid:#06x}  '
                f'{self.video:12s} {self.audio:24.24s} {self.other} {sd_position}')


def channel_rows(table: ChannelTable) -> list[Row]:
    """All channels, by number."""
    sd_positions = next((o.positions for o in table.orders if o.name == 'SD'), {})
    rows = []
    for transponder in table.transponders:
        for service in transponder.services.values():
            sd_position = sd_positions.get(service.number, '')
            rows.append(Row(
                ch=service.number,
                name=service.name,
                type=service.type_name,
                category=table.categories.get(service.category, ''),
                transponder=str(transponder.carrier),
                sid=service.id,
                video=str(service.video[0]) if service.video else '',
                audio=' '.join(map(str, service.audio)),
                other=' '.join(map(str, service.other)),
                sd_list_pos='=' if sd_position == service.number else sd_position))
    return sorted(rows)


def main() -> None:
    if len(sys.argv) != 2:
        sys.exit('usage: tkgs.py capture.ts | blob.bin')
    table = parse_table(load_blob(sys.argv[1]))
    rows = channel_rows(table)

    with open(CSV_FILE, 'w', encoding='utf-8') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(Row._fields)
        writer.writerows(rows)

    print(f'# list {table.name!r} (0x91 = {table.version}), '
          f'satellite {table.satellites[0].name}, {len(table.transponders)} transponders, '
          f'{len(rows)} services, lists {[order.name for order in table.orders]}')
    for row in rows:
        print(row)


if __name__ == '__main__':
    main()

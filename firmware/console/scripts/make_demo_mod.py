#!/usr/bin/env python3
"""Generate an original, spec-compliant 4-channel ProTracker (M.K.) .mod file
with authentic 8-bit PCM sampled instruments (Karplus-Strong guitar/harp pluck,
FM bell lead, crunchy Amiga synth bass, warm chord pad, kick, snare, hi-hat).

The resulting .mod plays identically in OpenMPT, VLC, Amiga ProTracker, and our
RP2040 firmware!
"""

import math
import pathlib
import random
import struct
import sys

# Standard ProTracker period table (C-1..B-3).
# At C-2 (period 428), PAL Amiga sample rate = 3546895 / 428 = 8287.14 Hz.
# A 32-sample single-cycle waveform played at C-2 sounds at 8287 / 32 = 259.0 Hz (C4);
# a 16-sample single-cycle waveform played at C-2 sounds at 518.0 Hz (C5) — bright and crisp!
PERIODS = {
    "C-1": 856, "C#1": 808, "D-1": 762, "D#1": 720, "E-1": 678, "F-1": 640,
    "F#1": 604, "G-1": 570, "G#1": 538, "A-1": 508, "A#1": 480, "B-1": 453,
    "C-2": 428, "C#2": 404, "D-2": 381, "D#2": 360, "E-2": 339, "F-2": 320,
    "F#2": 302, "G-2": 285, "G#2": 269, "A-2": 254, "A#2": 240, "B-2": 226,
    "C-3": 214, "C#3": 202, "D-3": 190, "D#3": 180, "E-3": 170, "F-3": 160,
    "F#3": 151, "G-3": 143, "G#3": 135, "A-3": 127, "A#3": 120, "B-3": 113,
}


def clamp_s8(v: float) -> int:
    return max(-127, min(127, int(round(v))))


def pack_s8(samples: list[int]) -> bytes:
    if len(samples) % 2 == 1:
        samples = samples + [0]
    return struct.pack(f"<{len(samples)}b", *samples)


def make_karplus_pluck(period_samples: int = 16, total_len: int = 2800) -> bytes:
    """Real Karplus-Strong plucked string sample (bright harp/guitar, C5 @ C-2)."""
    rng = random.Random(42)
    buf = [rng.uniform(-1.0, 1.0) for _ in range(period_samples)]
    # Remove DC from initial burst
    mean = sum(buf) / len(buf)
    buf = [x - mean for x in buf]
    out: list[int] = []
    idx = 0
    for n in range(total_len):
        cur = buf[idx]
        nxt = buf[(idx + 1) % period_samples]
        # Crisp bright pluck decay
        buf[idx] = 0.996 * (0.55 * cur + 0.45 * nxt)
        out.append(clamp_s8(cur * 124.0))
        idx = (idx + 1) % period_samples
    return pack_s8(out)


def make_amiga_lead_loop(cycle: int = 16) -> tuple[bytes, int, int]:
    """Bright classic Amiga 25%-ish harmonic synth lead (looped 16-sample cycle, C5 @ C-2)."""
    out: list[int] = []
    for i in range(cycle * 4):
        ph = 2.0 * math.pi * (i % cycle) / cycle
        v = (
            0.70 * math.sin(ph)
            + 0.45 * math.sin(2.0 * ph + 0.3)
            + 0.30 * math.sin(3.0 * ph)
            + 0.18 * math.sin(5.0 * ph)
        )
        out.append(clamp_s8(v * 82.0))
    data = pack_s8(out)
    return data, 0, len(data)


def make_fm_bell(period_samples: int = 16, total_len: int = 3200) -> bytes:
    """Classic Amiga DX7-style glassy FM chime sample (C5 @ C-2)."""
    out: list[int] = []
    for n in range(total_len):
        t = n / period_samples
        env = math.exp(-n / 1100.0)
        mod_idx = 2.4 * math.exp(-n / 550.0)
        mod = mod_idx * math.sin(2.0 * math.pi * 3.0 * t)
        v = math.sin(2.0 * math.pi * t + mod) * env
        out.append(clamp_s8(v * 122.0))
    return pack_s8(out)


def make_crunchy_bass_loop(cycle: int = 32) -> tuple[bytes, int, int]:
    """Rich Amiga saw+sub synth bass (looped, C4 @ C-2 with strong upper harmonics for piezo)."""
    out: list[int] = []
    for i in range(cycle * 4):
        p = (i % cycle) / cycle
        saw = (2.0 * p - 1.0)
        sq = 1.0 if p < 0.35 else -1.0
        v = 0.62 * saw + 0.38 * sq
        out.append(clamp_s8(v * 115.0))
    data = pack_s8(out)
    return data, 0, len(data)


def make_kick(total_len: int = 1400) -> bytes:
    """Punchy Amiga 8-bit sampled kick drum (fast pitch drop 1800 -> 180 Hz)."""
    out: list[int] = []
    phase = 0.0
    for n in range(total_len):
        freq = 180.0 + 1500.0 * math.exp(-n / 95.0)
        phase += 2.0 * math.pi * freq / 8287.0
        env = math.exp(-n / 280.0)
        # Slight hard saturation for punch on tiny speaker
        v = max(-1.0, min(1.0, 1.4 * math.sin(phase))) * env
        out.append(clamp_s8(v * 126.0))
    return pack_s8(out)


def make_snare(total_len: int = 1600) -> bytes:
    """Crisp Amiga 8-bit sampled snare (body tone + snappy filtered noise)."""
    rng = random.Random(1337)
    out: list[int] = []
    phase = 0.0
    prev = 0.0
    for n in range(total_len):
        phase += 2.0 * math.pi * (420.0 + 500.0 * math.exp(-n / 60.0)) / 8287.0
        body = math.sin(phase) * math.exp(-n / 180.0)
        noise_raw = rng.uniform(-1.0, 1.0)
        noise_hp = noise_raw - 0.5 * prev
        prev = noise_raw
        noise = noise_hp * math.exp(-n / 360.0)
        v = max(-1.0, min(1.0, 0.55 * body + 0.85 * noise))
        out.append(clamp_s8(v * 124.0))
    return pack_s8(out)


def make_hihat(total_len: int = 600) -> bytes:
    """Crisp metallic closed hi-hat."""
    rng = random.Random(9001)
    out: list[int] = []
    prev = 0.0
    for n in range(total_len):
        raw = rng.uniform(-1.0, 1.0)
        hp = raw - prev
        prev = raw
        env = math.exp(-n / 110.0)
        out.append(clamp_s8(max(-1.0, min(1.0, hp)) * env * 110.0))
    return pack_s8(out)


def encode_cell(note: str | None, sample: int = 0, effect: int = 0, param: int = 0) -> bytes:
    period = PERIODS[note] if note else 0
    b0 = (sample & 0xF0) | ((period >> 8) & 0x0F)
    b1 = period & 0xFF
    b2 = ((sample & 0x0F) << 4) | (effect & 0x0F)
    b3 = param & 0xFF
    return bytes([b0, b1, b2, b3])


def build_pattern(rows: list[tuple]) -> bytes:
    assert len(rows) == 64
    out = bytearray()
    for r in rows:
        assert len(r) == 4
        for cell in r:
            out.extend(encode_cell(*cell))
    return bytes(out)


def make_song_patterns() -> list[bytes]:
    # Pattern 0: Heroic Amiga intro & main theme (A minor -> F -> C -> G, classic demosce vibe!)
    # Samples: 1=Karplus Pluck, 2=Amiga Lead (loop), 3=FM Bell, 4=Crunchy Bass (loop),
    #          5=Kick, 6=Snare, 7=Hi-Hat
    E = (None, 0, 0, 0)

    p0 = [[E, E, E, E] for _ in range(64)]
    # Set crisp upbeat tempo (F05 speed + F88 = 136 BPM)
    p0[0][3] = ("C-2", 5, 0xF, 5)
    p0[1][3] = ("C-2", 7, 0xF, 136)

    # Classic 4-bar chord progression (16 rows per chord): Am -> F -> C -> G
    chords = [
        # (start_row, bass_note, arp_param, bell_note, lead_melody list of (offset, note, eff, param))
        (0,  "A-2", 0x37, "E-3", [
            (0, "A-2", 0x4, 0x42), (3, "C-3", 0, 0), (6, "E-3", 0x4, 0x43),
            (8, "G-3", 0, 0), (10, "E-3", 0, 0), (12, "D-3", 0, 0), (14, "C-3", 0, 0),
        ]),
        (16, "F-2", 0x47, "C-3", [
            (0, "F-2", 0x4, 0x42), (3, "A-2", 0, 0), (6, "C-3", 0x4, 0x43),
            (8, "F-3", 0, 0), (10, "E-3", 0, 0), (12, "C-3", 0, 0), (14, "A-2", 0, 0),
        ]),
        (32, "C-2", 0x47, "G-3", [
            (0, "E-3", 0x4, 0x42), (4, "G-3", 0x4, 0x43), (6, "E-3", 0, 0),
            (8, "C-3", 0, 0), (10, "D-3", 0, 0), (12, "E-3", 0x4, 0x42), (14, "G-3", 0, 0),
        ]),
        (48, "G-2", 0x47, "D-3", [
            (0, "D-3", 0x4, 0x43), (4, "B-2", 0, 0), (6, "D-3", 0, 0),
            (8, "G-3", 0x4, 0x53), (10, "F-3", 0, 0), (12, "E-3", 0, 0), (14, "D-3", 0, 0),
        ]),
    ]

    for base_r, bass_n, arp_p, bell_n, melody in chords:
        # Ch 0: Singing Amiga lead with vibrato
        for off, note, eff, param in melody:
            p0[base_r + off][0] = (note, 2, eff, param)
        # Ch 1: Sparkly Karplus-Strong arpeggio + FM bell accents
        p0[base_r + 0][1] = (bell_n, 3, 0xC, 46)
        for sub in (2, 4, 6, 8, 10, 12, 14):
            p0[base_r + sub][1] = (bass_n, 1, 0x0, arp_p)
        # Ch 2: Bouncy octave synth bass
        for sub in (0, 3, 6, 8, 11, 14):
            p0[base_r + sub][2] = (bass_n, 4, 0xC, 54 if sub % 4 == 0 else 40)
            if sub + 2 < 16:
                p0[base_r + sub + 2][2] = (None, 0, 0xA, 0x08)
        # Ch 3: Driving Amiga breakbeat drums
        for sub in range(16):
            r = base_r + sub
            if r in (0, 1):
                continue
            if sub in (0, 6, 8, 10):
                p0[r][3] = ("C-2", 5, 0xC, 62)
            elif sub in (4, 12):
                p0[r][3] = ("D-2", 6, 0xC, 58)
            elif sub % 2 == 1:
                p0[r][3] = ("E-2", 7, 0xC, 34)

    # Pattern 1: Energetic chorus + triumphant cadence & resolve!
    p1 = [[E, E, E, E] for _ in range(64)]
    chorus = [
        (0,  "A-2", 0x37, [
            (0, "A-3", 0x4, 0x53), (4, "G-3", 0, 0), (6, "E-3", 0, 0),
            (8, "A-3", 0x4, 0x53), (10, "G-3", 0, 0), (12, "E-3", 0, 0), (14, "D-3", 0, 0),
        ]),
        (16, "F-2", 0x47, [
            (0, "F-3", 0x4, 0x43), (3, "A-3", 0, 0), (6, "G-3", 0, 0),
            (8, "F-3", 0, 0), (10, "E-3", 0, 0), (12, "C-3", 0x4, 0x42), (14, "E-3", 0, 0),
        ]),
        (32, "G-2", 0x47, [
            (0, "G-3", 0x4, 0x53), (3, "B-3", 0, 0), (6, "A-3", 0, 0),
            (8, "G-3", 0, 0), (10, "E-3", 0, 0), (12, "D-3", 0x1, 0x04), (14, "G-3", 0, 0),
        ]),
        (48, "A-2", 0x37, [
            (0, "A-3", 0x4, 0x54), (6, "E-3", 0, 0), (8, "A-3", 0x4, 0x43),
            (12, None, 0xA, 0x0A), (14, None, 0xC, 0),
        ]),
    ]

    for base_r, bass_n, arp_p, melody in chorus:
        for off, note, eff, param in melody:
            p1[base_r + off][0] = (note, 2 if note else 0, eff, param)
        for sub in range(0, 16, 2):
            if base_r == 48 and sub >= 12:
                p1[base_r + sub][1] = (None, 0, 0xC, 0)
            else:
                s_idx = 3 if sub in (0, 8) else 1
                p1[base_r + sub][1] = (bass_n, s_idx, 0x0, arp_p)
        for sub in (0, 2, 4, 6, 8, 10, 12, 14):
            if base_r == 48 and sub >= 10:
                p1[base_r + sub][2] = (None, 0, 0xC, 0)
            else:
                p1[base_r + sub][2] = (bass_n, 4, 0xC, 56 if sub % 4 == 0 else 42)
        for sub in range(16):
            r = base_r + sub
            if base_r == 48 and sub >= 12:
                continue
            if sub in (0, 6, 8, 10):
                p1[r][3] = ("C-2", 5, 0xC, 64)
            elif sub in (4, 12, 14):
                p1[r][3] = ("D-2", 6, 0xC, 58)
            else:
                p1[r][3] = ("E-2", 7, 0xC, 36)

    return [build_pattern([tuple(row) for row in p0]), build_pattern([tuple(row) for row in p1])]


def build_mod(out_path: pathlib.Path) -> None:
    s1 = make_karplus_pluck()
    s2, s2_ls, s2_ll = make_amiga_lead_loop()
    s3 = make_fm_bell()
    s4, s4_ls, s4_ll = make_crunchy_bass_loop()
    s5 = make_kick()
    s6 = make_snare()
    s7 = make_hihat()

    # (name, data, vol, loop_start_bytes, loop_len_bytes)
    samples = [
        ("Karplus Pluck", s1, 56, 0, 0),
        ("Amiga Lead",    s2, 58, s2_ls, s2_ll),
        ("FM Bell",       s3, 52, 0, 0),
        ("Crunchy Bass",  s4, 54, s4_ls, s4_ll),
        ("Kick 808",      s5, 64, 0, 0),
        ("Snare Crisp",   s6, 60, 0, 0),
        ("Hi-Hat",        s7, 42, 0, 0),
    ]

    patterns = make_song_patterns()
    order = [0, 1]

    hdr = bytearray()
    # 20-byte song title
    hdr.extend(b"Mouse Quest MOD".ljust(20, b"\x00"))

    # 31 sample descriptors (30 bytes each)
    for i in range(31):
        if i < len(samples):
            name, data, vol, lstart, llen = samples[i]
            words = len(data) // 2
            ls_w = lstart // 2
            ll_w = max(1, llen // 2) if llen > 2 else 1
            hdr.extend(name.encode("ascii")[:22].ljust(22, b"\x00"))
            hdr.extend(struct.pack(">HBBHH", words, 0, vol, ls_w, ll_w))
        else:
            hdr.extend(b"\x00" * 22)
            hdr.extend(struct.pack(">HBBHH", 0, 0, 0, 0, 1))

    # Song length, restart byte, 128-byte order table, M.K. signature
    hdr.append(len(order))
    hdr.append(127)
    hdr.extend(bytes(order).ljust(128, b"\x00"))
    hdr.extend(b"M.K.")
    assert len(hdr) == 1084

    blob = bytearray(hdr)
    for p in patterns:
        assert len(p) == 1024
        blob.extend(p)
    for _, data, _, _, _ in samples:
        blob.extend(data)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(blob)
    print(f"generated valid ProTracker M.K. .mod: {out_path} ({len(blob)} bytes, {len(patterns)} patterns, {len(samples)} PCM samples)")


if __name__ == "__main__":
    dest = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else pathlib.Path("assets/mouse_quest.mod")
    build_mod(dest)

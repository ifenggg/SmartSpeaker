#!/usr/bin/env python3
"""Convert a PC-side WAV test voice into raw PCM for the S3 debug player.

Default output matches the Smart Speaker S3 debug asset:
    24000 Hz, signed 16-bit little-endian, mono.

The script handles 8/16/24/32-bit PCM WAV input, mono/stereo/multichannel,
and linear-interpolation resampling.  It uses only the Python standard
library.  The production XiaoZhi TTS path does not use this file.

Examples:
    python tools/wav_to_pcm.py
    python tools/wav_to_pcm.py docs/s3_test.wav main/assets/s3_test_24k.pcm
    python tools/wav_to_pcm.py --rate 44100 --stereo
"""

from __future__ import annotations

import argparse
import struct
import sys
import wave
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INPUT = PROJECT_ROOT / "docs" / "s3_test.wav"
DEFAULT_OUTPUT = PROJECT_ROOT / "main" / "assets" / "s3_test_24k.pcm"
DEFAULT_RATE = 24000


def decode_frames(raw: bytes, width: int, channels: int) -> list[list[float]]:
    frame_size = width * channels
    if frame_size <= 0 or len(raw) % frame_size != 0:
        raise ValueError(f"PCM size {len(raw)} is not a multiple of {frame_size}")

    frames: list[list[float]] = []
    if width == 1:
        for off in range(0, len(raw), frame_size):
            frames.append([(raw[off + c] - 128) / 128.0 for c in range(channels)])
    elif width == 2:
        for off in range(0, len(raw), frame_size):
            frames.append([struct.unpack_from("<h", raw, off + 2 * c)[0] / 32768.0
                           for c in range(channels)])
    elif width == 3:
        for off in range(0, len(raw), frame_size):
            frame = []
            for c in range(channels):
                p = off + 3 * c
                value = raw[p] | (raw[p + 1] << 8) | (raw[p + 2] << 16)
                if value & 0x800000:
                    value -= 0x1000000
                frame.append(value / 8388608.0)
            frames.append(frame)
    elif width == 4:
        for off in range(0, len(raw), frame_size):
            frames.append([struct.unpack_from("<i", raw, off + 4 * c)[0] / 2147483648.0
                           for c in range(channels)])
    else:
        raise ValueError(f"unsupported sample width: {width}")
    return frames


def to_channels(frames: list[list[float]], target_channels: int) -> list[list[float]]:
    if not frames:
        return []
    source_channels = len(frames[0])
    if target_channels == 1:
        if source_channels == 1:
            return frames
        return [[sum(frame) / source_channels] for frame in frames]
    if target_channels == 2:
        if source_channels == 1:
            return [[frame[0], frame[0]] for frame in frames]
        if source_channels == 2:
            return frames
        mono = [sum(frame) / source_channels for frame in frames]
        return [[value, value] for value in mono]
    raise ValueError(f"unsupported target channel count: {target_channels}")


def resample(frames: list[list[float]], source_rate: int, target_rate: int) -> list[list[float]]:
    if source_rate <= 0 or target_rate <= 0:
        raise ValueError("sample rates must be positive")
    if source_rate == target_rate or not frames:
        return frames

    source_frames = len(frames)
    output_frames = max(1, int(round(source_frames * target_rate / source_rate)))
    result: list[list[float]] = []
    channels = len(frames[0])
    for i in range(output_frames):
        pos = i * source_rate / target_rate
        i0 = int(pos)
        if i0 >= source_frames - 1:
            result.append(frames[-1][:])
            continue
        frac = pos - i0
        a = frames[i0]
        b = frames[i0 + 1]
        result.append([a[c] + (b[c] - a[c]) * frac for c in range(channels)])
    return result


def encode_pcm(frames: list[list[float]], channels: int) -> bytes:
    out = bytearray(len(frames) * channels * 2)
    off = 0
    for frame in frames:
        for sample in frame:
            value = int(round(sample * 32767.0))
            value = max(-32768, min(32767, value))
            struct.pack_into("<h", out, off, value)
            off += 2
    return bytes(out)


def convert(input_path: Path, output_path: Path, rate: int, channels: int) -> None:
    if not input_path.is_file():
        raise FileNotFoundError(f"input WAV not found: {input_path}")

    with wave.open(str(input_path), "rb") as wav:
        source_channels = wav.getnchannels()
        width = wav.getsampwidth()
        source_rate = wav.getframerate()
        source_frames = wav.getnframes()
        compression = wav.getcomptype()
        raw = wav.readframes(source_frames)

    if compression != "NONE":
        raise ValueError(f"compressed WAV is not supported: {compression}")

    print(f"input : {input_path}")
    print(f"        {source_rate} Hz, {width * 8}-bit, {source_channels} ch, "
          f"{source_frames} frames ({source_frames / source_rate:.3f} s)")

    frames = decode_frames(raw, width, source_channels)
    frames = to_channels(frames, channels)
    frames = resample(frames, source_rate, rate)
    pcm = encode_pcm(frames, channels)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(pcm)

    out_frames = len(pcm) // (channels * 2)
    print(f"output: {output_path}")
    print(f"        {rate} Hz, 16-bit, {channels} ch, {out_frames} frames "
          f"({out_frames / rate:.3f} s), {len(pcm)} bytes")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("output", nargs="?", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--rate", type=int, default=DEFAULT_RATE,
                        help=f"target sample rate (default {DEFAULT_RATE})")
    parser.add_argument("--stereo", action="store_true",
                        help="write two channels instead of mono; mono is duplicated")
    args = parser.parse_args()

    try:
        convert(args.input, args.output, args.rate, 2 if args.stereo else 1)
    except Exception as exc:  # noqa: BLE001
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

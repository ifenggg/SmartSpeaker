#!/usr/bin/env python3
"""把 PC 端测试语音 WAV 转成 WROOM 测试固件直接可用的 PCM 资源。

固定输出格式（固件 main/hw_test_config.h 与之一致）：
    44100 Hz / 16-bit 有符号小端 / 双声道 / 原始 PCM（无 WAV 头、无帧头）

电脑端完成全部转换，MCU 端只做 memcpy + I2S 写：
    * 位宽：8-bit(无符号) / 16-bit / 24-bit / 32-bit PCM -> 16-bit；
    * 声道：单声道复制到左右声道；>2 声道先平均成单声道再复制；
    * 采样率：任意 -> 44100 Hz（加窗 sinc 插值；降采样时自动收窄截止频率，
      避免混叠）。

用法（在工程根目录执行）：
    python tools/wav_to_pcm.py
    python tools/wav_to_pcm.py docs/wroom_test.wav main/assets/wroom_test.pcm

只依赖 Python 标准库，不需要 numpy / ffmpeg。
输入必须是未压缩的 PCM WAV；压缩 WAV（ADPCM 等）请先用 Audacity 或
ffmpeg 转成 "WAV (PCM signed 16-bit)" 再跑本脚本。
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import wave
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INPUT = PROJECT_ROOT / "docs" / "wroom_test.wav"
DEFAULT_OUTPUT = PROJECT_ROOT / "main" / "assets" / "wroom_test.pcm"

TARGET_RATE = 44100
TARGET_CHANNELS = 2
TARGET_WIDTH = 2  # bytes per sample, signed 16-bit little-endian
FRAME_BYTES = TARGET_CHANNELS * TARGET_WIDTH

# 重采样滤波器：单侧 8 个抽头（共 17 个），Hamming 窗。
RESAMPLE_HALF_TAPS = 8


def decode_frames(raw: bytes, width: int, channels: int) -> list[list[float]]:
    """把交错 PCM 字节解码成 [-1, 1] 的逐帧浮点样本。"""
    frame_size = width * channels
    if frame_size <= 0:
        raise ValueError(f"invalid frame size: width={width} channels={channels}")
    if len(raw) % frame_size != 0:
        raise ValueError(
            f"raw PCM size {len(raw)} is not a multiple of frame size {frame_size}"
        )

    frames: list[list[float]] = []
    if width == 1:
        # 8-bit WAV PCM 是无符号的
        for off in range(0, len(raw), frame_size):
            frames.append([(raw[off + c] - 128) / 128.0 for c in range(channels)])
    elif width == 2:
        for off in range(0, len(raw), frame_size):
            frames.append([
                struct.unpack_from("<h", raw, off + 2 * c)[0] / 32768.0
                for c in range(channels)
            ])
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
            frames.append([
                struct.unpack_from("<i", raw, off + 4 * c)[0] / 2147483648.0
                for c in range(channels)
            ])
    else:
        raise ValueError(f"unsupported sample width: {width} bytes")
    return frames


def to_stereo(frames: list[list[float]]) -> list[tuple[float, float]]:
    """任意声道数 -> 双声道。单声道复制，>2 声道先平均。"""
    if not frames:
        return []
    channels = len(frames[0])
    if channels == 1:
        return [(f[0], f[0]) for f in frames]
    if channels == 2:
        return [(f[0], f[1]) for f in frames]
    return [
        (sum(f) / channels, sum(f) / channels)
        for f in frames
    ]


def _sinc_resample_channel(samples: list[float], src_rate: int, dst_rate: int) -> list[float]:
    """单声道加窗 sinc 重采样。"""
    n = len(samples)
    if n == 0 or src_rate == dst_rate:
        return samples[:]

    ratio = dst_rate / src_rate
    out_len = max(1, int(round(n * ratio)))
    # 上采样时截止在源奈奎斯特；下采样时收窄到目标奈奎斯特，防止混叠。
    cutoff = 1.0 if ratio >= 1.0 else ratio
    half = RESAMPLE_HALF_TAPS
    out = [0.0] * out_len

    for i in range(out_len):
        pos = i / ratio
        i0 = int(pos)
        acc = 0.0
        norm = 0.0
        lo = max(0, i0 - half + 1)
        hi = min(n - 1, i0 + half)
        for j in range(lo, hi + 1):
            x = pos - j
            if x == 0.0:
                s = cutoff
            else:
                tx = math.pi * cutoff * x
                s = math.sin(tx) / (math.pi * x)
            # Hamming 窗，中心 x=0 处为 1
            w = 0.54 + 0.46 * math.cos(math.pi * x / (half + 1)) if abs(x) < half + 1 else 0.0
            h = s * w
            acc += samples[j] * h
            norm += h
        out[i] = acc / norm if norm != 0.0 else samples[min(i0, n - 1)]
    return out


def resample(stereo: list[tuple[float, float]], src_rate: int) -> list[tuple[float, float]]:
    if src_rate <= 0:
        raise ValueError(f"invalid source sample rate: {src_rate}")
    if src_rate == TARGET_RATE or not stereo:
        return stereo

    left = _sinc_resample_channel([f[0] for f in stereo], src_rate, TARGET_RATE)
    right = _sinc_resample_channel([f[1] for f in stereo], src_rate, TARGET_RATE)
    return list(zip(left, right))


def encode_s16le(stereo: list[tuple[float, float]]) -> bytes:
    out = bytearray(len(stereo) * FRAME_BYTES)
    off = 0
    for left, right in stereo:
        for sample in (left, right):
            value = int(round(sample * 32767.0))
            if value > 32767:
                value = 32767
            elif value < -32768:
                value = -32768
            struct.pack_into("<h", out, off, value)
            off += 2
    return bytes(out)


def describe_pcm(pcm: bytes) -> str:
    """检查生成结果，避免把空音频烧进固件。"""
    count = len(pcm) // 2
    peak = 0
    sumsq = 0.0
    dc = 0.0
    for i in range(count):
        v = struct.unpack_from("<h", pcm, 2 * i)[0]
        peak = max(peak, abs(v))
        sumsq += float(v) * float(v)
        dc += v
    frames = count // TARGET_CHANNELS
    duration = frames / TARGET_RATE if TARGET_RATE else 0.0
    if count == 0:
        return "空音频（0 样本）"
    rms = math.sqrt(sumsq / count)
    peak_dbfs = 20.0 * math.log10(peak / 32768.0) if peak > 0 else -120.0
    rms_dbfs = 20.0 * math.log10(rms / 32768.0) if rms > 0 else -120.0
    return (
        f"frames={frames} 时长={duration:.3f}s 峰值={peak}({peak_dbfs:.1f} dBFS) "
        f"RMS={rms:.0f}({rms_dbfs:.1f} dBFS) 直流={dc / count:.1f}"
    )


def convert(input_path: Path, output_path: Path) -> int:
    if not input_path.is_file():
        raise FileNotFoundError(f"input WAV not found: {input_path}")

    with wave.open(str(input_path), "rb") as wav:
        channels = wav.getnchannels()
        width = wav.getsampwidth()
        src_rate = wav.getframerate()
        src_frames = wav.getnframes()
        compression = wav.getcomptype()
        raw = wav.readframes(src_frames)

    if compression != "NONE":
        raise ValueError(
            f"compressed WAV is not supported (compression={compression!r}); "
            "convert to plain PCM WAV first"
        )

    print(f"input : {input_path}")
    print(f"        {src_rate} Hz, {width * 8}-bit, {channels} ch, {src_frames} frames "
          f"({src_frames / src_rate:.3f} s)")

    frames = decode_frames(raw, width, channels)
    stereo = to_stereo(frames)
    stereo = resample(stereo, src_rate)
    pcm = encode_s16le(stereo)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(pcm)

    print(f"output: {output_path}")
    print(f"        {TARGET_RATE} Hz, 16-bit, {TARGET_CHANNELS} ch, {len(pcm)} bytes")
    print(f"check : {describe_pcm(pcm)}")

    peak_zero = all(b == 0 for b in pcm)
    if peak_zero:
        print("warning: 生成的 PCM 全是 0，检查输入 WAV 是否静音", file=sys.stderr)
        return 2
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", nargs="?", type=Path, default=DEFAULT_INPUT,
                        help=f"输入 WAV（默认 {DEFAULT_INPUT}）")
    parser.add_argument("output", nargs="?", type=Path, default=DEFAULT_OUTPUT,
                        help=f"输出原始 PCM（默认 {DEFAULT_OUTPUT}）")
    args = parser.parse_args()

    try:
        code = convert(args.input, args.output)
    except Exception as exc:  # noqa: BLE001 - CLI 需要清晰报错
        print(f"error: {exc}", file=sys.stderr)
        return 1

    print("done. 重新编译：idf.py build（测试模式见 docs/WROOM_HW_TEST.md）")
    return code


if __name__ == "__main__":
    raise SystemExit(main())

# Savitech encoder mode 1 after lossy

Each file contains two consecutive stereo codec frames, input indices 2 and 3 (zero-based), from the pinned Savitech V5.2.5 **encoder**. Frame 2 has a nonzero synthetic noise head and a silent 96-sample source tail. It is encoded as lossy on both channels. Frame 3 has 240 silent source samples per channel. Its mode-1 prediction block includes the crossfade of the preceding *source* tail, which must be 96 zeros, followed by 240 zeros. Both encoded channels use LPC order 5, shift 0 and Rice parameter 0.

The independent [Rust parser test](../../../tests/vendor_mode1.rs) checks the frame-2 lossy flags, the mode-1 fields and every frame-3 prefix and PCM value. It also checks underrun rejection after truncating an unscrambled mode-1 channel. A capture from the vendor encoder is not a vendor decoder or live receiver test. This silence witness does not cover nonzero warm-up/prefix samples or other LPC orders. Later transitions, including the anomalous frame 27 from the original capture, are excluded. This fixture is separate from the 36-entry oracle manifest, which contains only mode-0 compressed samples.

| Rate / input bits | Bytes per channel | Fixture bytes | Fixture SHA256 |
| --- | ---: | ---: | --- |
| 44100 / 16 | 306 | 1228 | `5dad3d1aace09c816274b218bc43f9a062d5bc7c6bcf65abda9d745602b3f2f7` |
| 44100 / 24 | 459 | 1840 | `379ebd3e164f55ad99b89e7dff7da3d01d7c15c361bb6d7de6377150d22cf4e0` |
| 48000 / 16 | 281 | 1128 | `7ce288d98024165d550fdf7ffb254675c7af2aa8a6920cd482d1d9d201651c96` |
| 48000 / 24 | 421 | 1688 | `31e0eb1635f4b6ef3d45e74a36a02ccc1d49dee606812efd57328465a96cfda4` |

## Reproduce locally

The test does not require the vendor library, QEMU or Python. Optional reproduction below uses the same original 32-frame synthetic source, little-endian interleaved stereo and Python's `Random(107)`, reset for each depth. Run from the repository root with the preexisting offline oracle setup.

- Encoder `vendor_ref/aosp-lhdc-v525/libs/arm64-v8a/liblhdcv5.so` SHA256: `756da551dcca2d238fc180ca2c85ac20f8978a78ab7ba6acb18970103bf375fb`.
- Unmodified `tools/oracle_driver.c` SHA256: `549e23117a6e387a8b40ade2ec4f8f4e7f04e4047e78e452f798f1239d1dfe37`; the original compiled driver SHA256 was `b46a60364f19d3a8697a81d9b30bce7413292e15231ad3ac43ad6d0fde59cb9e` (the executable hash can vary with the toolchain).
- Source SHA256: S16 `f4c61edbc82ade67e0af162c0a5c55737737afe2aea7c151db08e8cdb91c6b2c`; S24 `a7748783e5fe1ad4acfa5975d9ef99330896ded0a7444bf455022df2a0ad2bb3`. Input samples are identical across the two sample rate settings at each depth.

```sh
work=$(mktemp -d)
python3 - "$work" <<'PY'
from pathlib import Path
from random import Random
import sys

dst = Path(sys.argv[1])
for bits in (16, 24):
    amp = 1 << (bits - 1)
    rng = Random(107)
    pcm = bytearray()
    for f in range(32):
        for i in range(240):
            if (f in (2, 8, 14, 20, 26) and i < 144) or f == 24:
                left, right = (rng.randrange(-amp, amp) for _ in range(2))
            elif f in (5, 11, 17, 23, 29):
                left, right = (i - 123) * (1 if bits == 16 else 5), (i - 119) * -2
            else:
                left, right = 0, 0
            for sample in (left, right):
                pcm.extend(sample.to_bytes(bits // 8, "little", signed=True))
    (dst / f"source-{bits}.pcm").write_bytes(pcm)
PY
aarch64-linux-gnu-gcc -O2 -Wall -Wextra -static tools/oracle_driver.c -lm -o "$work/oracle_driver"
qemu=$(command -v qemu-aarch64-static || command -v qemu-aarch64)
lib="$PWD/vendor_ref/aosp-lhdc-v525/libs/arm64-v8a/liblhdcv5.so"
for sr in 44100 48000; do
    for bits in 16 24; do
        name="$sr-$bits"
        "$qemu" "$work/oracle_driver" --lib "$lib" --sr "$sr" --bits "$bits" \
            --bitrate-inx 7 --frame-dur 50 --mtu 1000 --interval 20 \
            --lossless 1 --lossless-status 1 --lossless-raw 0 --vbr 0 \
            --in "$work/source-$bits.pcm" --out "$work/$name.enc" --meta "$work/$name.json"
    done
done
python3 - "$work" <<'PY'
import json
from pathlib import Path
import sys

work = Path(sys.argv[1])
fixtures = Path("tools/vectors/vendor_mode1")
for sr in (44100, 48000):
    for bits in (16, 24):
        name = f"{sr}-{bits}"
        meta = json.loads((work / f"{name}.json").read_text())
        assert meta["block_size"] == 240 and meta["input_frames"] == 32
        prev, cur = meta["calls"][2:4]
        assert prev["call_idx"] == 2 and cur["call_idx"] == 3
        assert prev["out_frames"] == cur["out_frames"] == 1
        assert prev["offset"] + prev["written"] == cur["offset"]
        wire = (work / f"{name}.enc").read_bytes()
        assert len(wire) == meta["total_written"]
        assert wire[prev["offset"]:cur["offset"] + cur["written"]] == (fixtures / f"{name}.bin").read_bytes()
PY
```

Run `cargo test --locked --test vendor_mode1` for the standalone fixture test. Only the two captured codec frames per format are tracked, not generated PCM, vendor code, or the compiled driver.

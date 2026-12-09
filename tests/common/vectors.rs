//! Oracle vector loading: minimal JSON reader + PCM helpers.
#![allow(dead_code)]

use std::path::{Path, PathBuf};

#[derive(Debug, Clone)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    pub fn get(&self, key: &str) -> &Json {
        match self {
            Json::Obj(kv) => kv
                .iter()
                .find(|(k, _)| k == key)
                .map(|(_, v)| v)
                .unwrap_or_else(|| panic!("missing key {key}")),
            _ => panic!("not an object when looking up {key}"),
        }
    }
    pub fn u64(&self) -> u64 {
        match self {
            Json::Num(n) => *n as u64,
            _ => panic!("not a number: {self:?}"),
        }
    }
    pub fn str(&self) -> &str {
        match self {
            Json::Str(s) => s,
            _ => panic!("not a string"),
        }
    }
    pub fn arr(&self) -> &[Json] {
        match self {
            Json::Arr(a) => a,
            _ => panic!("not an array"),
        }
    }
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

impl<'a> Parser<'a> {
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn expect(&mut self, c: u8) {
        self.ws();
        assert_eq!(
            self.s[self.i], c,
            "json: expected {:?} at {}",
            c as char, self.i
        );
        self.i += 1;
    }
    fn value(&mut self) -> Json {
        self.ws();
        match self.s[self.i] {
            b'{' => {
                self.i += 1;
                let mut kv = vec![];
                loop {
                    self.ws();
                    if self.s[self.i] == b'}' {
                        self.i += 1;
                        break;
                    }
                    if !kv.is_empty() {
                        self.expect(b',');
                    }
                    let k = self.string();
                    self.expect(b':');
                    kv.push((k, self.value()));
                }
                Json::Obj(kv)
            }
            b'[' => {
                self.i += 1;
                let mut a = vec![];
                loop {
                    self.ws();
                    if self.s[self.i] == b']' {
                        self.i += 1;
                        break;
                    }
                    if !a.is_empty() {
                        self.expect(b',');
                    }
                    a.push(self.value());
                }
                Json::Arr(a)
            }
            b'"' => Json::Str(self.string()),
            b't' => {
                self.i += 4;
                Json::Bool(true)
            }
            b'f' => {
                self.i += 5;
                Json::Bool(false)
            }
            b'n' => {
                self.i += 4;
                Json::Null
            }
            _ => {
                let st = self.i;
                while self.i < self.s.len()
                    && matches!(
                        self.s[self.i],
                        b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'
                    )
                {
                    self.i += 1;
                }
                Json::Num(
                    std::str::from_utf8(&self.s[st..self.i])
                        .unwrap()
                        .parse()
                        .unwrap(),
                )
            }
        }
    }
    fn string(&mut self) -> String {
        self.ws();
        assert_eq!(self.s[self.i], b'"');
        self.i += 1;
        let st = self.i;
        while self.s[self.i] != b'"' {
            assert_ne!(self.s[self.i], b'\\', "escapes unsupported in manifest");
            self.i += 1;
        }
        let out = String::from_utf8(self.s[st..self.i].to_vec()).unwrap();
        self.i += 1;
        out
    }
}

pub fn parse_json(text: &str) -> Json {
    Parser {
        s: text.as_bytes(),
        i: 0,
    }
    .value()
}

pub fn vectors_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tools")
        .join("vectors")
}

pub struct Vector {
    pub mode: String,
    pub signal: String,
    pub sr: u32,
    pub bits: u32,
    pub bitrate_inx: u32,
    pub mtu: u32,
    pub lossless_init: bool,
    pub lossless_status: bool,
    pub lossless_raw: bool,
    pub frame_sizes: Vec<usize>,
    pub encoded: Vec<u8>,
    /// Interleaved L/R source PCM, one `i32` per sample.
    pub pcm: Vec<i32>,
    pub interval: u32,
    pub n: usize,
}

impl Vector {
    pub fn name(&self) -> String {
        format!("{}/{}", self.mode, self.signal)
    }
    pub fn is_lossless_mode(&self) -> bool {
        self.mode.starts_with("lless")
    }
    /// Source samples of one channel for frame `f`.
    pub fn frame_pcm(&self, f: usize, ch: usize) -> Vec<i32> {
        (0..self.n)
            .map(|i| self.pcm[(f * self.n + i) * 2 + ch])
            .collect()
    }
    pub fn frame_bytes(&self, f: usize) -> &[u8] {
        let off: usize = self.frame_sizes[..f].iter().sum();
        &self.encoded[off..off + self.frame_sizes[f]]
    }
}

pub fn unpack_pcm(bytes: &[u8], bits: u32) -> Vec<i32> {
    match bits {
        16 => bytes
            .chunks_exact(2)
            .map(|c| i16::from_le_bytes([c[0], c[1]]) as i32)
            .collect(),
        24 => bytes
            .chunks_exact(3)
            .map(|c| {
                (((c[0] as u32) | ((c[1] as u32) << 8) | ((c[2] as u32) << 16)) << 8) as i32 >> 8
            })
            .collect(),
        _ => panic!("unsupported bits {bits}"),
    }
}

pub fn pack_pcm(samples: &[i32], bits: u32) -> Vec<u8> {
    let mut out = Vec::new();
    for &s in samples {
        match bits {
            16 => out.extend_from_slice(&(s as i16).to_le_bytes()),
            24 => out.extend_from_slice(&s.to_le_bytes()[..3]),
            _ => panic!("unsupported bits {bits}"),
        }
    }
    out
}

pub fn load_vectors() -> Vec<Vector> {
    let dir = vectors_dir();
    let m = parse_json(&std::fs::read_to_string(dir.join("manifest.json")).expect("manifest.json"));
    let n = m.get("samples_per_frame_per_ch").u64() as usize;
    let interval = m.get("frame_duration_0p1ms").u64() as u32;
    m.get("vectors")
        .arr()
        .iter()
        .map(|e| {
            let bits = e.get("bits").u64() as u32;
            let pcm_bytes = std::fs::read(dir.join(e.get("pcm_file").str())).unwrap();
            Vector {
                mode: e.get("mode").str().to_string(),
                signal: e.get("signal").str().to_string(),
                sr: e.get("sr").u64() as u32,
                bits,
                bitrate_inx: e.get("bitrate_inx").u64() as u32,
                mtu: e.get("mtu").u64() as u32,
                lossless_init: e.get("lossless_init").u64() != 0,
                lossless_status: e.get("lossless_status").u64() != 0,
                lossless_raw: e.get("lossless_raw").u64() != 0,
                frame_sizes: e
                    .get("frame_sizes")
                    .arr()
                    .iter()
                    .map(|x| x.u64() as usize)
                    .collect(),
                encoded: std::fs::read(dir.join(e.get("encoded_file").str())).unwrap(),
                pcm: unpack_pcm(&pcm_bytes, bits),
                interval,
                n,
            }
        })
        .collect()
}

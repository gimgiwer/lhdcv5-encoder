// Copyright (C) 2025, The Android Open Source Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use std::collections::VecDeque;

pub struct CircularBuffer {
    bytes: VecDeque<u8>,
    limit: usize,
    frames: usize,
}

impl CircularBuffer {
    pub fn new(limit: usize) -> Self {
        Self {
            bytes: VecDeque::with_capacity(limit),
            limit,
            frames: 0,
        }
    }
    pub fn reset(&mut self) {
        self.bytes.clear();
        self.frames = 0;
    }
    pub fn item_count(&self) -> usize {
        self.frames
    }
    pub fn len(&self) -> usize {
        self.bytes.len()
    }
    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }
    pub fn empty_len(&self) -> usize {
        self.limit - self.len()
    }

    pub fn get(&mut self, out: &mut [u8]) {
        let count = self.len().min(out.len());
        let (head, tail) = self.bytes.as_slices();
        let split = head.len().min(count);
        out[..split].copy_from_slice(&head[..split]);
        out[split..count].copy_from_slice(&tail[..count - split]);
        self.bytes.drain(..count);
        self.frames = 0;
    }
    pub fn put(&mut self, frame: &[u8]) -> Option<usize> {
        if frame.is_empty() || frame.len() > self.empty_len() {
            return None;
        }
        self.bytes.extend(frame.iter().copied());
        self.frames += 1;
        Some(self.frames)
    }
}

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
use std::mem::MaybeUninit;
use std::slice;

// Output written through this view must stay initialized for Rust callers.
pub(super) struct PacketOutput<'a>(&'a mut [MaybeUninit<u8>]);

impl<'a> PacketOutput<'a> {
    pub(super) fn initialized(bytes: &'a mut [u8]) -> Self {
        // SAFETY: MaybeUninit<u8> has the same layout as u8. The only write
        // operation on this view copies initialized bytes.
        Self(unsafe { slice::from_raw_parts_mut(bytes.as_mut_ptr().cast(), bytes.len()) })
    }

    pub(super) fn writable(bytes: &'a mut [MaybeUninit<u8>]) -> Self {
        Self(bytes)
    }

    pub(super) fn len(&self) -> usize {
        self.0.len()
    }

    pub(super) fn prefix(self, len: usize) -> Self {
        Self(&mut self.0[..len])
    }

    fn copy_from(&mut self, start: usize, bytes: &[u8]) {
        let dst = &mut self.0[start..start + bytes.len()];
        // SAFETY: The slices are disjoint, and the destination has room for
        // every byte. Copying initializes only this range.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), dst.as_mut_ptr().cast(), bytes.len());
        }
    }
}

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
        self.get_output(PacketOutput::initialized(out));
    }

    pub(super) fn get_output(&mut self, mut out: PacketOutput<'_>) {
        let count = self.len().min(out.len());
        let (head, tail) = self.bytes.as_slices();
        let split = head.len().min(count);
        out.copy_from(0, &head[..split]);
        out.copy_from(split, &tail[..count - split]);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_output_copies_wrapped_bytes_and_preserves_suffix() {
        let mut queue = CircularBuffer::new(8);
        assert!(queue.put(&[1, 2, 3, 4, 5, 6]).is_some());
        let mut head = [0; 5];
        queue.get(&mut head);
        assert_eq!(head, [1, 2, 3, 4, 5]);
        assert!(queue.put(&[7, 8, 9, 10, 11, 12]).is_some());
        assert_eq!(
            queue.bytes.as_slices(),
            (&[6, 7, 8][..], &[9, 10, 11, 12][..])
        );

        let mut out = [MaybeUninit::uninit(); 8];
        out[7].write(0xA5);
        queue.get_output(PacketOutput::writable(&mut out));
        assert!(queue.is_empty());
        assert_eq!(queue.item_count(), 0);

        // SAFETY: The first seven bytes were copied and the last was initialized above.
        let bytes = unsafe { out.map(|b| b.assume_init()) };
        assert_eq!(bytes, [6, 7, 8, 9, 10, 11, 12, 0xA5]);
    }
}

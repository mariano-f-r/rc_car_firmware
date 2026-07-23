#[derive(Debug)]
pub struct PacketBuf {
    buf: [u32; 9],
    write: usize,
    header: bool,
}

impl PacketBuf {
    pub fn new() -> Self {
        PacketBuf {
            buf: [0; 9],
            write: 0,
            header: false,
        }
    }

    pub fn push_pop(&mut self, word: u32) -> Option<Packet> {
        if !self.header {
            if PacketBuf::valid_header(word) {
                self.push(word);
                self.header = true;
            }

            return None;
        } else if word < 41680 {
            self.push(word);
            if self.write == 0 {
                let mut channels = [0u32; 8];

                channels.clone_from_slice(&self.buf[1..]);

                let out = Packet(channels);

                self.header = false;

                return Some(out);
            } else {
                return None;
            }
        }
        None
    }

    fn push(&mut self, word: u32) {
        self.buf[self.write] = word;
        self.write = (self.write + 1) % 9;
    }

    fn valid_header(word: u32) -> bool {
        word > 100000
    }
}

/// Max channel range [20834, 41669]
#[derive(Debug)]
pub struct Packet(pub [u32; 8]);

impl Packet {
    pub fn channel(&self, channel: usize) -> Result<u32, PacketErr> {
        if channel < 9 {
            Ok(self.0[channel])
        } else {
            Err(PacketErr::BadChannel)
        }
    }
}

#[derive(Debug)]
pub enum PacketErr {
    BadChannel,
}

/// Hands out indices, reusing the one released last.
#[derive(Clone, Debug, Default)]
pub(crate) struct IndexPool {
    free: Vec<u32>,
    counter: u32,
}

impl IndexPool {
    pub fn request(&mut self) -> u32 {
        self.free.pop().unwrap_or_else(|| {
            self.counter += 1;
            self.counter - 1
        })
    }

    pub fn release(&mut self, index: u32) {
        self.free.push(index);
    }
}

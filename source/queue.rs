//! Bounded event queue. SPSC (single-producer, single-consumer) design:
//! sensor task pushes, FSM task pops. No heap, no dynamic allocation.
//!
//! The queue uses a circular buffer; on overflow `push` returns `false` so
//! the caller can log a queue-overflow anomaly. Dropping an event is *vastly*
//! preferable to blocking the sensor task or panicking.

use crate::EventId;

/// Compile-time-sized event queue. `N` is the maximum number of in-flight
/// events; one slot is always wasted to distinguish empty from full.
pub struct EventQueue<const N: usize> {
    buf: [EventId; N],
    head: usize,
    tail: usize,
}

impl<const N: usize> Default for EventQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> EventQueue<N> {
    /// Create an empty queue. `const`, so it can live in a `static`.
    pub const fn new() -> Self {
        Self {
            buf: [EventId::None; N],
            head: 0,
            tail: 0,
        }
    }

    /// Enqueue an event. Returns `false` if the queue was full and the event
    /// was dropped (the caller should log this as an anomaly).
    pub fn push(&mut self, e: EventId) -> bool {
        let next = (self.head + 1) % N;
        if next == self.tail {
            return false; // full
        }
        self.buf[self.head] = e;
        self.head = next;
        true
    }

    /// Dequeue an event. Returns `None` if the queue is empty.
    pub fn pop(&mut self) -> Option<EventId> {
        if self.head == self.tail {
            return None;
        }
        let e = self.buf[self.tail];
        self.tail = (self.tail + 1) % N;
        Some(e)
    }

    /// Is the queue empty?
    pub fn is_empty(&self) -> bool {
        self.head == self.tail
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn push_pop_roundtrip() {
        let mut q: EventQueue<8> = EventQueue::new();
        assert!(q.is_empty());
        assert!(q.push(EventId::GroundArmCommand));
        assert!(q.push(EventId::PropLoadComplete));
        assert_eq!(q.pop(), Some(EventId::GroundArmCommand));
        assert_eq!(q.pop(), Some(EventId::PropLoadComplete));
        assert_eq!(q.pop(), None);
    }

    #[test]
    fn full_queue_drops() {
        let mut q: EventQueue<4> = EventQueue::new();
        // capacity is N-1 = 3
        assert!(q.push(EventId::GroundArmCommand));
        assert!(q.push(EventId::PropLoadComplete));
        assert!(q.push(EventId::EngineStartCommand));
        assert!(!q.push(EventId::Touchdown), "should be full");
    }
}

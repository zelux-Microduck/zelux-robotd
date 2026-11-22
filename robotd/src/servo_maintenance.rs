//! Bounded hand-off from the robot IPC task to the control thread.
//!
//! A request crosses this queue before any actuator operation. The IPC task never receives a
//! bus handle; only the control loop owns the receiver and may complete a request.

use std::sync::Mutex;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender, TrySendError};
use std::time::Duration;

use duck_ipc_proto::ServoSessionCommand;

pub const QUEUE_CAPACITY: usize = 8;
pub const DEFAULT_REPLY_TIMEOUT: Duration = Duration::from_millis(750);

pub type Reply = Result<Vec<u8>, String>;

pub struct Request {
    pub command: ServoSessionCommand,
    reply: SyncSender<Reply>,
    deadline: std::time::Instant,
}

impl Request {
    pub fn expired(&self) -> bool {
        std::time::Instant::now() >= self.deadline
    }

    pub fn complete(self, result: Reply) {
        let _ = self.reply.send(result);
    }
}

pub struct ServoMaintenanceQueue {
    sender: SyncSender<Request>,
    receiver: Mutex<Receiver<Request>>,
}

impl Default for ServoMaintenanceQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl ServoMaintenanceQueue {
    pub fn new() -> Self {
        let (sender, receiver) = mpsc::sync_channel(QUEUE_CAPACITY);
        Self {
            sender,
            receiver: Mutex::new(receiver),
        }
    }

    /// Enqueue without waiting. Full queues fail closed rather than delaying the 50 Hz loop.
    pub fn enqueue(&self, command: ServoSessionCommand) -> Result<Receiver<Reply>, QueueError> {
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        let request = Request {
            command,
            reply: reply_tx,
            deadline: std::time::Instant::now() + DEFAULT_REPLY_TIMEOUT,
        };
        self.sender.try_send(request).map_err(|error| match error {
            TrySendError::Full(_) => QueueError::Full,
            TrySendError::Disconnected(_) => QueueError::Closed,
        })?;
        Ok(reply_rx)
    }

    /// Called only by the control thread. At most one command is consumed per control tick.
    pub fn try_next(&self) -> Option<Request> {
        self.receiver.lock().ok()?.try_recv().ok()
    }

    pub fn wait(reply: Receiver<Reply>, timeout: Duration) -> Result<Vec<u8>, QueueError> {
        match reply.recv_timeout(timeout) {
            Ok(Ok(data)) => Ok(data),
            Ok(Err(reason)) => Err(QueueError::Rejected(reason)),
            Err(RecvTimeoutError::Timeout) => Err(QueueError::Timeout),
            Err(RecvTimeoutError::Disconnected) => Err(QueueError::Closed),
        }
    }
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum QueueError {
    #[error("servo maintenance queue is full")]
    Full,
    #[error("servo maintenance queue is closed")]
    Closed,
    #[error("servo maintenance operation timed out")]
    Timeout,
    #[error("servo maintenance operation refused: {0}")]
    Rejected(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snapshot() -> ServoSessionCommand {
        ServoSessionCommand::Snapshot
    }

    #[test]
    fn control_thread_completes_a_queued_request() {
        let queue = ServoMaintenanceQueue::new();
        let reply = queue.enqueue(snapshot()).unwrap();
        let request = queue.try_next().expect("queued command");
        assert_eq!(request.command, snapshot());
        request.complete(Ok(vec![1, 2, 3]));
        assert_eq!(
            ServoMaintenanceQueue::wait(reply, Duration::from_millis(1)).unwrap(),
            vec![1, 2, 3]
        );
    }

    #[test]
    fn queue_is_bounded_and_refuses_overflow() {
        let queue = ServoMaintenanceQueue::new();
        let mut replies = Vec::new();
        for _ in 0..QUEUE_CAPACITY {
            replies.push(queue.enqueue(snapshot()).unwrap());
        }
        assert_eq!(queue.enqueue(snapshot()).unwrap_err(), QueueError::Full);
        for reply in replies {
            drop(reply);
            queue.try_next().expect("drain queued request");
        }
    }

    #[test]
    fn absent_control_thread_times_out_without_blocking_forever() {
        let queue = ServoMaintenanceQueue::new();
        let reply = queue.enqueue(snapshot()).unwrap();
        assert_eq!(
            ServoMaintenanceQueue::wait(reply, Duration::from_millis(1)).unwrap_err(),
            QueueError::Timeout
        );
    }
}

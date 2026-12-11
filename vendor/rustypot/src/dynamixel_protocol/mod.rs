use serialport::SerialPort;

mod packet;
use packet::{InstructionPacket, Packet, StatusPacket};

mod v1;
pub(crate) use v1::hd1910_calibrate_center;
use v1::V1;

mod v2;
use v2::V2;

use crate::Result;

#[derive(Debug)]
enum ProtocolKind {
    V1(V1),
    V2(V2),
}

#[derive(Debug)]
/// Raw dynamixel communication messages controller (protocol v1 or v2)
pub struct DynamixelProtocolHandler {
    protocol: ProtocolKind,
    post_delay: Option<Duration>,
    rx_fifo_bytes: Option<std::num::NonZeroUsize>,
}

impl DynamixelProtocolHandler {
    /// Creates a protocol v1 communication IO.
    ///
    /// For more information on protocol v1, please refer to <https://emanual.robotis.com/docs/en/dxl/protocol1/>
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::{DynamixelProtocolHandler, servo::dynamixel::mx};
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// let pos =
    ///     mx::read_present_position(&dph, serial_port.as_mut(), 11).expect("Communication error");
    /// println!("Motor MX ID: 11 present position: {:?}", pos);
    /// ```
    pub fn v1() -> Self {
        Self::v1_with_rx_fifo(None)
    }

    /// Limit the burst of status bytes produced by each v1 sync-read instruction.
    pub fn v1_with_rx_fifo(rx_fifo_bytes: Option<std::num::NonZeroUsize>) -> Self {
        DynamixelProtocolHandler {
            protocol: ProtocolKind::V1(V1),
            post_delay: None,
            rx_fifo_bytes,
        }
    }
    /// Creates a protocol v2 communication IO.
    ///
    /// For more information on protocol v2, please refer to <https://emanual.robotis.com/docs/en/dxl/protocol2/>
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::{DynamixelProtocolHandler, servo::dynamixel::xl320};
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v2();
    ///
    /// let pos =
    ///     xl320::read_present_position(&dph, serial_port.as_mut(), 11).expect("Communication error");
    /// println!("Motor XL-320 ID: 11 present position: {:?}", pos);
    /// ```
    pub fn v2() -> Self {
        DynamixelProtocolHandler {
            protocol: ProtocolKind::V2(V2),
            post_delay: None,
            rx_fifo_bytes: None,
        }
    }

    /// Set a delay after each communication.
    pub fn with_post_delay(self, delay: Duration) -> Self {
        DynamixelProtocolHandler {
            post_delay: Some(delay),
            ..self
        }
    }

    /// Send a ping instruction.
    ///
    /// Ping the motor with specified `id`.
    /// Returns an [CommunicationErrorKind] if the communication fails.
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::DynamixelProtocolHandler;
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// match dph
    ///     .ping(serial_port.as_mut(), 42)
    ///     .expect("Communication error")
    /// {
    ///     true => println!("Motor 42 found!"),
    ///     false => println!("Motor 42 did not respond"),
    /// }
    /// ```
    pub fn ping(&self, serial_port: &mut dyn serialport::SerialPort, id: u8) -> Result<bool> {
        match &self.protocol {
            ProtocolKind::V1(p) => p.ping(serial_port, id),
            ProtocolKind::V2(p) => p.ping(serial_port, id),
        }
    }

    /// Send a reboot instruction.
    ///
    /// Reboot the motor with specified `id`.
    /// Returns an [CommunicationErrorKind] if the communication fails.
    pub fn reboot(&self, serial_port: &mut dyn serialport::SerialPort, id: u8) -> Result<bool> {
        match &self.protocol {
            ProtocolKind::V1(p) => p.reboot(serial_port, id),
            ProtocolKind::V2(p) => p.reboot(serial_port, id),
        }
    }

    /// Factory reset instruction.
    ///
    /// Reset the Control Table of DYNAMIXEL to the factory default values.
    /// Please note that conserving ID and/or Baudrate is only supported on protocol v2.
    pub fn factory_reset(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        id: u8,
        conserve_id_only: bool,
        conserve_id_and_baudrate: bool,
    ) -> Result<()> {
        match &self.protocol {
            ProtocolKind::V1(p) => {
                if conserve_id_only || conserve_id_and_baudrate {
                    return Err(Box::new(CommunicationErrorKind::Unsupported));
                }
                p.factory_reset(serial_port, id, conserve_id_only, conserve_id_and_baudrate)
            }
            ProtocolKind::V2(p) => {
                p.factory_reset(serial_port, id, conserve_id_only, conserve_id_and_baudrate)
            }
        }
    }

    /// Reads raw register bytes.
    ///
    /// Sends a read instruction to the motor and wait for the status packet in response.
    /// Returns raw bytes without interpretation.
    /// For higher level methods, check the [device] implementation.
    ///
    /// # Arguments
    ///
    /// * `serial_port` - the serial port to use for communication
    /// * `id` - id of the motor
    /// * `addr` - register address
    /// * `length` - number of bytes to read
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::DynamixelProtocolHandler;
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// // Read 2 bytes from register address 36 of motor 10
    /// let bytes = dph
    ///     .read(serial_port.as_mut(), 10, 36, 2)
    ///     .expect("Communication error");
    /// assert_eq!(bytes.len(), 2);
    /// ```
    pub fn read(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        id: u8,
        addr: u8,
        length: u8,
    ) -> Result<Vec<u8>> {
        let res = match &self.protocol {
            ProtocolKind::V1(p) => p.read(serial_port, id, addr, length),
            ProtocolKind::V2(p) => p.read(serial_port, id, addr, length),
        };
        if let Some(delay) = self.post_delay {
            std::thread::sleep(delay);
        }
        res
    }

    /// Writes raw bytes to register.
    ///
    /// Sends a write instruction with the raw bytes as parameter to the motor.
    /// Wait for the status packet in response.
    /// For higher level methods, check the [device] implementation.
    ///
    /// # Arguments
    ///
    /// * `serial_port` - the serial port to use for communication
    /// * `id` - id of the motor
    /// * `addr` - register address
    /// * `data` - raw bytes to write
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::DynamixelProtocolHandler;
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// // Write a single byte to register address 24 of motor 33
    /// dph.write(serial_port.as_mut(), 33, 24, &vec![0])
    ///    .expect("Communication error");
    /// ```
    pub fn write(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        id: u8,
        addr: u8,
        data: &[u8],
    ) -> Result<()> {
        match &self.protocol {
            ProtocolKind::V1(p) => p.write(serial_port, id, addr, data),
            ProtocolKind::V2(p) => p.write(serial_port, id, addr, data),
        }?;
        if let Some(delay) = self.post_delay {
            std::thread::sleep(delay);
        }
        Ok(())
    }

    pub fn write_fb(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        id: u8,
        addr: u8,
        data: &[u8],
    ) -> Result<Vec<u8>> {
        match &self.protocol {
            ProtocolKind::V1(p) => {
                let res = p.write_fb(serial_port, id, addr, data);
                if let Some(delay) = self.post_delay {
                    std::thread::sleep(delay);
                }
                res
            }
            ProtocolKind::V2(_) => Err(Box::new(CommunicationErrorKind::Unsupported)),
        }
    }

    /// Reads raw register bytes from multiple ids at once.
    ///
    /// Sends a sync read instruction to the specified motors and wait for the status packet in response.
    /// Returns raw bytes without interpretation.
    /// For higher level methods, check the [device] implementation.
    ///
    /// *Note: sync read support on protocol v1 depends on usb to serial hardware used!*
    ///
    /// # Arguments
    ///
    /// * `serial_port` - the serial port to use for communication
    /// * `ids` - specfied motors id
    /// * `addr` - register address
    /// * `length` - number of bytes to read
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::DynamixelProtocolHandler;
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// // Read a single byte from motor 10, 11 and 12 (addr 43)
    /// let resp = dph
    ///     .sync_read(serial_port.as_mut(), &[10, 11, 12], 43, 1)
    ///     .expect("Communication error");
    ///
    /// assert_eq!(resp.len(), 3);
    /// for bytes in resp {
    ///     assert_eq!(bytes.len(), 1);
    /// }
    /// ```
    pub fn sync_read(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        ids: &[u8],
        addr: u8,
        length: u8,
    ) -> Result<Vec<Vec<u8>>> {
        match &self.protocol {
            ProtocolKind::V1(p) => p.sync_read(serial_port, ids, addr, length, self.rx_fifo_bytes),
            ProtocolKind::V2(p) => p.sync_read(serial_port, ids, addr, length, None),
        }
    }

    /// Write raw bytes to multiple ids at once.
    ///
    /// Sends a sync write instruction to the specified motors.
    /// No status response is sent back.
    /// For higher level methods, check the [device] implementation.
    ///
    /// # Arguments
    ///
    /// * `serial_port` - the serial port to use for communication
    /// * `ids` - specfied motors id
    /// * `addr` - register address
    /// * `data` - bytes to write to each motor
    ///
    /// # Examples
    /// ```no_run
    /// use rustypot::DynamixelProtocolHandler;
    /// use std::time::Duration;
    ///
    /// let mut serial_port = serialport::new("/dev/ttyACM0", 1_000_000)
    ///     .timeout(Duration::from_millis(10))
    ///     .open()
    ///     .expect("Failed to open port");
    ///
    /// let dph = DynamixelProtocolHandler::v1();
    ///
    /// // In a single message
    /// //  * writes 0 to register 25 of motor 40
    /// //  * writes 1 to register 25 of motor 41
    /// dph.sync_write(serial_port.as_mut(), &[40, 41], 25, &[vec![0], vec![1]])
    ///    .expect("Communication error");
    /// ```
    pub fn sync_write(
        &self,
        serial_port: &mut dyn serialport::SerialPort,
        ids: &[u8],
        addr: u8,
        data: &[Vec<u8>],
    ) -> Result<()> {
        match &self.protocol {
            ProtocolKind::V1(p) => p.sync_write(serial_port, ids, addr, data),
            ProtocolKind::V2(p) => p.sync_write(serial_port, ids, addr, data),
        }
    }
}

trait Protocol<P: Packet> {
    fn ping(&self, port: &mut dyn SerialPort, id: u8) -> Result<bool> {
        self.send_instruction_packet(port, P::ping_packet(id).as_ref())?;

        Ok(self.read_status_packet(port, id).is_ok())
    }

    fn reboot(&self, port: &mut dyn SerialPort, id: u8) -> Result<bool> {
        self.send_instruction_packet(port, P::reboot_packet(id).as_ref())?;

        Ok(self.read_status_packet(port, id).is_ok())
    }

    fn factory_reset(
        &self,
        port: &mut dyn SerialPort,
        id: u8,
        conserve_id_only: bool,
        conserve_id_and_baudrate: bool,
    ) -> Result<()> {
        self.send_instruction_packet(
            port,
            P::factory_reset_packet(id, conserve_id_only, conserve_id_and_baudrate).as_ref(),
        )?;
        self.read_status_packet(port, id).map(|_| ())
    }

    fn read(&self, port: &mut dyn SerialPort, id: u8, addr: u8, length: u8) -> Result<Vec<u8>> {
        self.send_instruction_packet(port, P::read_packet(id, addr, length).as_ref())?;
        self.read_status_packet(port, id)
            .map(|sp| sp.params().to_vec())
    }
    fn write(&self, port: &mut dyn SerialPort, id: u8, addr: u8, data: &[u8]) -> Result<()> {
        self.send_instruction_packet(port, P::write_packet(id, addr, data).as_ref())?;
        self.read_status_packet(port, id).map(|_| ())
    }

    fn write_fb(
        &self,
        port: &mut dyn SerialPort,
        id: u8,
        addr: u8,
        data: &[u8],
    ) -> Result<Vec<u8>> {
        self.send_instruction_packet(port, P::write_packet(id, addr, data).as_ref())?;
        self.read_status_packet(port, id)
            .map(|sp| sp.params().to_vec())
    }

    fn sync_read(
        &self,
        port: &mut dyn SerialPort,
        ids: &[u8],
        addr: u8,
        length: u8,
        rx_fifo_bytes: Option<std::num::NonZeroUsize>,
    ) -> Result<Vec<Vec<u8>>> {
        if P::HEADER_SIZE == 4 {
            validate_sync_request(ids, length)?;
            let timeout = port.timeout();
            let deadline = std::time::Instant::now() + timeout;
            let result = (|| -> Result<Vec<Vec<u8>>> {
                // Discard pre-transaction residual input in one bounded ioctl rather than
                // allocating bytes_to_read() or sleeping/retrying a flush loop.
                port.clear(serialport::ClearBuffer::Input)?;
                let mut transport = DeadlinePort { port, deadline };
                // Each status has six framing bytes. Drain every reply before
                // asking the next group; all groups share the original deadline.
                let group_size = rx_fifo_bytes.map_or(ids.len(), |fifo| {
                    (fifo.get() / (usize::from(length) + 6)).max(1)
                });
                let mut replies = Vec::with_capacity(ids.len());
                for group in ids.chunks(group_size) {
                    std::io::Write::write_all(
                        &mut transport,
                        &P::sync_read_packet(group, addr, length).to_bytes(),
                    )?;
                    replies.extend(collect_v1_sync::<P, _>(&mut transport, group, length)?);
                }
                Ok(replies)
            })()
            .map_err(|error| {
                let kind = error
                    .downcast_ref::<std::io::Error>()
                    .map_or(std::io::ErrorKind::InvalidData, std::io::Error::kind);
                std::io::Error::new(
                    kind,
                    format!("sync_read address={addr} length={length}: {error}"),
                )
                .into()
            });
            // Always restore the caller's timeout, including after parsing/IO failure.
            let restored = port.set_timeout(timeout);
            return match (result, restored) {
                (Err(error), _) => Err(error),
                (Ok(_), Err(error)) => Err(error.into()),
                (Ok(data), Ok(())) => Ok(data),
            };
        }
        self.send_instruction_packet(port, P::sync_read_packet(ids, addr, length).as_ref())?;
        let mut result = Vec::new();
        for id in ids {
            let sp = self.read_status_packet(port, *id).map_err(|error| {
                std::io::Error::other(format!(
                    "sync_read address={addr} length={length} reply_index={} expected_id={id}: {error}",
                    result.len()
                ))
            })?;
            result.push(sp.params().to_vec());
        }
        Ok(result)
    }
    fn sync_write(
        &self,
        port: &mut dyn SerialPort,
        ids: &[u8],
        addr: u8,
        data: &[Vec<u8>],
    ) -> Result<()> {
        self.send_instruction_packet(port, P::sync_write_packet(ids, addr, data).as_ref())?;
        Ok(())
    }

    const MAX_FLUSH_RETRIES: usize = 3;
    const FLUSH_RETRY_DELAY_MS: u64 = 5;

    fn flush_if_needed(
        &self,
        port: &mut dyn SerialPort,
        max_retries: usize,
        flush_after_delay: Duration,
    ) -> Result<()> {
        for _attempt in 1..=max_retries {
            if self.is_input_buffer_empty(port)? {
                return Ok(());
            }
            // log::warn!(
            //     "Input buffer not empty before sending instruction, flushing... (retry {}/{})",
            //     attempt,
            //     max_retries
            // );
            self.flush(port)?;
            std::thread::sleep(flush_after_delay);
        }
        if self.is_input_buffer_empty(port)? {
            Ok(())
        } else {
            // log::error!("Could not flush input buffer before sending instruction");
            Err(Box::new(CommunicationErrorKind::TimeoutError))
        }
    }

    fn send_instruction_packet(
        &self,
        port: &mut dyn SerialPort,
        packet: &dyn InstructionPacket<P>,
    ) -> Result<()> {
        // Before we send an instruction
        // The input buffer should always be empty
        // (if not, it means that an old corrupted message need to be flushed)
        self.flush_if_needed(
            port,
            Self::MAX_FLUSH_RETRIES,
            Duration::from_millis(Self::FLUSH_RETRY_DELAY_MS),
        )?;

        // log::debug!(">>> {:?}", packet.to_bytes());

        match port.write_all(&packet.to_bytes()) {
            Ok(_) => Ok(()),
            Err(_) => Err(Box::new(CommunicationErrorKind::TimeoutError)),
        }
    }
    fn read_status_packet(
        &self,
        port: &mut dyn SerialPort,
        sender_id: u8,
    ) -> Result<Box<dyn StatusPacket<P>>> {
        let data = read_status_bytes::<P, _>(port, sender_id)?;

        // log::debug!("<<< {data:?}");

        P::status_packet(&data, sender_id).map_err(|error| {
            Box::new(std::io::Error::other(format!(
                "status validation expected_id={sender_id} frame={data:02x?}: {error}"
            ))) as Box<dyn std::error::Error>
        })
    }

    fn is_input_buffer_empty(&self, port: &mut dyn SerialPort) -> Result<bool> {
        let n = port.bytes_to_read()? as usize;
        Ok(n == 0)
    }

    fn flush(&self, port: &mut dyn SerialPort) -> Result<()> {
        let n = port.bytes_to_read()? as usize;
        if n > 0 {
            // log::info!("Needed to flush serial port ({n} bytes)...");
            let mut buff = vec![0u8; n];
            port.read_exact(&mut buff)?;
        }

        Ok(())
    }
}

use std::{fmt, time::Duration};

/// One timeout budget for the entire transaction, not a fresh timeout for every servo/byte.
struct DeadlinePort<'a> {
    port: &'a mut dyn SerialPort,
    deadline: std::time::Instant,
}

impl std::io::Read for DeadlinePort<'_> {
    fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
        let remaining = self
            .deadline
            .checked_duration_since(std::time::Instant::now())
            .filter(|left| !left.is_zero())
            .ok_or_else(|| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "sync transaction deadline")
            })?;
        self.port.set_timeout(remaining)?;
        self.port.read(bytes)
    }
}

impl std::io::Write for DeadlinePort<'_> {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        let remaining = self
            .deadline
            .checked_duration_since(std::time::Instant::now())
            .filter(|left| !left.is_zero())
            .ok_or_else(|| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "sync transaction deadline")
            })?;
        self.port.set_timeout(remaining)?;
        self.port.write(bytes)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.port.flush()
    }
}

fn validate_sync_request(ids: &[u8], length: u8) -> Result<()> {
    if ids.is_empty()
        || ids.len() > 251
        || length == 0
        || length > 253
        || ids.iter().any(|id| *id >= 254)
        || ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id))
    {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "invalid sync-read IDs or length",
        )
        .into());
    }
    Ok(())
}

/// Bounded, request-shaped v1 collector. Noise before a marker may be discarded, but an
/// identified corrupt, duplicate or unexpected reply fails the whole transaction. No partial
/// feedback or retransmission. A same-ID stale frame is not distinguishable on this wire.
fn collect_v1_sync<P: Packet, R: std::io::Read + ?Sized>(
    reader: &mut R,
    ids: &[u8],
    length: u8,
) -> Result<Vec<Vec<u8>>> {
    validate_sync_request(ids, length)?;
    let mut replies: Vec<Option<Vec<u8>>> = vec![None; ids.len()];
    let mut noise_budget = 256usize + 2 * ids.len();
    for _ in ids {
        let mut marker = 0;
        while marker < 2 {
            let mut byte = [0];
            reader.read_exact(&mut byte)?;
            if byte[0] == 255 {
                marker += 1;
            } else {
                marker = 0;
            }
            noise_budget = noise_budget.checked_sub(1).ok_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "sync noise budget exhausted",
                )
            })?;
        }
        let mut tail = [0; 2];
        reader.read_exact(&mut tail)?;
        let id = tail[0];
        let index = ids
            .iter()
            .position(|expected| *expected == id)
            .ok_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("unexpected sync ID {id}"),
                )
            })?;
        if replies[index].is_some() || usize::from(tail[1]) != usize::from(length) + 2 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                format!("duplicate ID or request-length mismatch for ID {id}"),
            )
            .into());
        }
        let mut frame = vec![255, 255, id, tail[1]];
        frame.resize(usize::from(length) + 6, 0);
        reader.read_exact(&mut frame[4..])?;
        let status = P::status_packet(&frame, id)?;
        if !status.errors().is_empty() {
            return Err(std::io::Error::other(format!(
                "servo ID {id} status errors: {:?}",
                status.errors()
            ))
            .into());
        }
        replies[index] = Some(status.params().to_vec());
    }
    // Return request order even when replies arrived out of order.
    Ok(replies.into_iter().map(Option::unwrap).collect())
}

#[cfg(test)]
mod bounded_sync_tests {
    use super::*;
    use std::io::{Cursor, Read};

    fn frame(id: u8, data: &[u8]) -> Vec<u8> {
        let mut bytes = vec![255, 255, id, (data.len() + 2) as u8, 0];
        bytes.extend(data);
        bytes.push(!bytes[2..].iter().fold(0u8, |a, b| a.wrapping_add(*b)));
        bytes
    }

    #[test]
    fn reordered_replies_are_returned_in_request_order() {
        let mut stream = Cursor::new([frame(11, &[2, 3]), frame(10, &[4, 5])].concat());
        assert_eq!(
            collect_v1_sync::<v1::PacketV1, _>(&mut stream, &[10, 11], 2).unwrap(),
            vec![vec![4, 5], vec![2, 3]]
        );
    }

    #[test]
    fn noise_and_fragmentation_are_bounded() {
        struct Fragments(Cursor<Vec<u8>>);
        impl Read for Fragments {
            fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
                self.0.read(&mut buf[..1])
            }
        }
        let mut stream = Fragments(Cursor::new([vec![0, 255, 0, 17], frame(10, &[7])].concat()));
        assert_eq!(
            collect_v1_sync::<v1::PacketV1, _>(&mut stream, &[10], 1).unwrap(),
            vec![vec![7]]
        );
        assert!(
            collect_v1_sync::<v1::PacketV1, _>(&mut Cursor::new(vec![0; 1024]), &[10], 1).is_err()
        );
    }

    #[test]
    fn rejects_duplicate_unexpected_bad_length_checksum_and_truncated_frames() {
        let mut bad_crc = frame(10, &[7]);
        *bad_crc.last_mut().unwrap() ^= 1;
        let truncated = frame(10, &[7])[..6].to_vec();
        for bytes in [
            [frame(10, &[7]), frame(10, &[7])].concat(),
            frame(12, &[7]),
            frame(10, &[7, 8]),
            bad_crc,
            truncated,
            frame(10, &[7]),
        ] {
            assert!(
                collect_v1_sync::<v1::PacketV1, _>(&mut Cursor::new(bytes), &[10, 11], 1).is_err()
            );
        }
    }

    #[test]
    fn invalid_requests_fail_before_any_read_and_recovery_is_explicit() {
        for (ids, length) in [
            (vec![], 1),
            (vec![10, 10], 1),
            (vec![254], 1),
            (vec![10], 0),
        ] {
            let mut reader = Cursor::new(frame(10, &[7]));
            assert!(collect_v1_sync::<v1::PacketV1, _>(&mut reader, &ids, length).is_err());
            assert_eq!(reader.position(), 0);
        }
        let mut fresh = Cursor::new(frame(10, &[8]));
        assert_eq!(
            collect_v1_sync::<v1::PacketV1, _>(&mut fresh, &[10], 1).unwrap(),
            vec![vec![8]]
        );
    }

    #[test]
    fn servo_status_error_and_oversized_requests_fail_closed() {
        let mut bad = frame(10, &[7]);
        bad[4] = 1;
        *bad.last_mut().unwrap() = !bad[2..bad.len() - 1]
            .iter()
            .fold(0u8, |a, b| a.wrapping_add(*b));
        assert!(collect_v1_sync::<v1::PacketV1, _>(&mut Cursor::new(bad), &[10], 1).is_err());
        assert!(validate_sync_request(&(0..252).collect::<Vec<_>>(), 1).is_err());
        assert!(validate_sync_request(&[10], 254).is_err());
    }

    #[cfg(unix)]
    #[test]
    fn next_transaction_discards_queued_residual_and_recovers_after_corruption() {
        use std::io::Write;
        use std::sync::mpsc;
        let (mut host, mut device) = serialport::TTYPort::pair().unwrap();
        let original = Duration::from_millis(500);
        host.set_timeout(original).unwrap();
        device.set_timeout(Duration::from_secs(1)).unwrap();
        let (ready_tx, ready_rx) = mpsc::channel();
        let (next_tx, next_rx) = mpsc::channel();
        let responder = std::thread::spawn(move || {
            let mut request = [0; 9];
            device.read_exact(&mut request).unwrap();
            let mut corrupt = frame(10, &[1]);
            *corrupt.last_mut().unwrap() ^= 1;
            device.write_all(&corrupt).unwrap();
            next_rx.recv().unwrap();
            // This old, valid same-ID reply must be drained before the new request.
            device.write_all(&frame(10, &[2])).unwrap();
            ready_tx.send(()).unwrap();
            device.read_exact(&mut request).unwrap();
            device.write_all(&frame(10, &[3])).unwrap();
            next_rx.recv().unwrap(); // Keep the PTY alive until host consumes feedback.
        });
        assert!(V1.sync_read(&mut host, &[10], 56, 1, None).is_err());
        assert_eq!(host.timeout(), original);
        next_tx.send(()).unwrap();
        ready_rx.recv().unwrap();
        assert_eq!(
            V1.sync_read(&mut host, &[10], 56, 1, None).unwrap(),
            vec![vec![3]]
        );
        assert_eq!(host.timeout(), original);
        next_tx.send(()).unwrap();
        responder.join().unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn fifo_sized_reads_require_every_group_and_return_request_order() {
        use std::{io::Write, sync::mpsc};
        for corrupt_last in [false, true] {
            let (mut host, mut device) = serialport::TTYPort::pair().unwrap();
            host.set_timeout(Duration::from_millis(500)).unwrap();
            device.set_timeout(Duration::from_secs(1)).unwrap();
            let (done, wait) = mpsc::channel();
            let responder = std::thread::spawn(move || {
                for group in [&[10, 11, 12][..], &[13, 14]] {
                    let mut request = vec![0; 8 + group.len()];
                    device.read_exact(&mut request).unwrap();
                    assert_eq!(&request[4..7], &[0x82, 56, 15]);
                    assert_eq!(&request[7..request.len() - 1], group);
                    for &id in group.iter().rev() {
                        let mut bytes = frame(id, &[id; 15]);
                        if corrupt_last && id == 13 {
                            *bytes.last_mut().unwrap() ^= 1;
                        }
                        device.write_all(&bytes).unwrap();
                    }
                }
                wait.recv().unwrap();
            });
            let handler =
                DynamixelProtocolHandler::v1_with_rx_fifo(std::num::NonZeroUsize::new(64));
            let result = handler.sync_read(&mut host, &[10, 11, 12, 13, 14], 56, 15);
            if corrupt_last {
                assert!(result.is_err());
            } else {
                assert_eq!(
                    result.unwrap(),
                    (10..=14).map(|id| vec![id; 15]).collect::<Vec<_>>()
                );
            }
            done.send(()).unwrap();
            responder.join().unwrap();
        }
    }

    #[cfg(unix)]
    #[test]
    fn shared_deadline_expires_without_partial_feedback_and_restores_timeout() {
        use std::io::Write;
        let (mut host, mut device) = serialport::TTYPort::pair().unwrap();
        let original = Duration::from_millis(100);
        host.set_timeout(original).unwrap();
        device.set_timeout(Duration::from_secs(1)).unwrap();
        let (done, wait) = std::sync::mpsc::channel();
        let responder = std::thread::spawn(move || {
            let mut request = [0; 9]; // One ID per instruction when only one reply fits.
            device.read_exact(&mut request).unwrap();
            std::thread::sleep(Duration::from_millis(60));
            let _ = device.write_all(&frame(10, &[7]));
            device.read_exact(&mut request).unwrap();
            std::thread::sleep(Duration::from_millis(80));
            let _ = device.write_all(&frame(11, &[8]));
            wait.recv().unwrap();
        });
        let error = V1
            .sync_read(&mut host, &[10, 11], 56, 1, std::num::NonZeroUsize::new(7))
            .unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::TimedOut
        );
        assert_eq!(host.timeout(), original);
        done.send(()).unwrap();
        responder.join().unwrap();
    }
}

fn read_status_bytes<P: Packet, R: std::io::Read + ?Sized>(
    port: &mut R,
    sender_id: u8,
) -> Result<Vec<u8>> {
    let mut header = vec![0u8; P::HEADER_SIZE];
    read_frame_part(port, &mut header, "header", sender_id, &[])?;
    // Never trust the length of a frame addressed to a different servo.
    // Fail closed, without scanning ahead or retrying this transaction.
    if P::HEADER_SIZE == 4 {
        validate_v1_header(&header, sender_id)?;
    }
    let mut payload = vec![0u8; P::get_payload_size(&header)?];
    read_frame_part(port, &mut payload, "payload", sender_id, &header)?;
    header.extend(payload);
    Ok(header)
}

fn validate_v1_header(header: &[u8], sender_id: u8) -> Result<()> {
    let reason = if header.len() != 4 {
        Some("header length")
    } else if header[..2] != [255, 255] {
        Some("frame marker")
    } else if header[2] != sender_id {
        Some("sender mismatch")
    } else if header[3] < 2 {
        Some("payload length below minimum")
    } else {
        None
    };
    if let Some(reason) = reason {
        return Err(Box::new(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            format!("Parsing error: {reason}; expected_id={sender_id} header={header:02x?}"),
        )));
    }
    Ok(())
}

// Equivalent to read_exact, but preserve only the bytes actually received on failure.
// No retries of a failed transaction, no extra reads after an error, no fabricated zero bytes.
fn read_frame_part<R: std::io::Read + ?Sized>(
    port: &mut R,
    bytes: &mut [u8],
    stage: &str,
    sender_id: u8,
    header: &[u8],
) -> Result<()> {
    let mut received = 0;
    while received < bytes.len() {
        let error = match port.read(&mut bytes[received..]) {
            Ok(0) => std::io::Error::from(std::io::ErrorKind::UnexpectedEof),
            Ok(count) => {
                received += count;
                continue;
            }
            Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(error) => error,
        };
        return Err(Box::new(std::io::Error::new(error.kind(), format!(
            "status {stage} expected_id={sender_id} received={received}/{} header={header:02x?} partial={:02x?}: {error}",
            bytes.len(), &bytes[..received]
        ))));
    }
    Ok(())
}

#[cfg(test)]
mod header_regression_tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn fragmented_reply_is_read_without_changing_frame_boundaries() {
        struct Fragmented(Cursor<Vec<u8>>);
        impl std::io::Read for Fragmented {
            fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
                std::io::Read::read(&mut self.0, &mut bytes[..1])
            }
        }
        let expected = vec![255, 255, 22, 3, 0, 7, 223];
        let mut reader = Fragmented(Cursor::new(expected.clone()));
        assert_eq!(
            read_status_bytes::<v1::PacketV1, _>(&mut reader, 22).unwrap(),
            expected
        );
    }

    #[test]
    fn timeout_reports_partial_bytes_and_does_not_retry() {
        struct Timeout {
            calls: usize,
        }
        impl std::io::Read for Timeout {
            fn read(&mut self, bytes: &mut [u8]) -> std::io::Result<usize> {
                self.calls += 1;
                if self.calls == 1 {
                    bytes[0] = 255;
                    return Ok(1);
                }
                Err(std::io::ErrorKind::TimedOut.into())
            }
        }
        let mut reader = Timeout { calls: 0 };
        let error = read_status_bytes::<v1::PacketV1, _>(&mut reader, 22).unwrap_err();
        assert_eq!(reader.calls, 2);
        assert!(error.to_string().contains("received=1/4"));
        assert!(error.to_string().contains("partial=[ff]"));
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::TimedOut
        );
    }

    #[test]
    fn diagnostics_distinguish_header_causes_and_preserve_received_bytes() {
        for (header, reason) in [
            (vec![255, 255, 0, 22], "sender mismatch"),
            (vec![0, 255, 22, 17], "frame marker"),
            (vec![255, 255, 22, 1], "payload length below minimum"),
        ] {
            let error = validate_v1_header(&header, 22).unwrap_err().to_string();
            assert!(error.contains(reason), "{error}");
            assert!(error.contains("expected_id=22"));
            assert!(error.contains(&format!("{header:02x?}")));
        }
        let error = read_status_bytes::<v1::PacketV1, _>(&mut Cursor::new(vec![255, 255, 22]), 22)
            .unwrap_err()
            .to_string();
        assert!(
            error.contains("header expected_id=22 received=3/4"),
            "{error}"
        );
        assert!(error.contains("partial=[ff, ff, 16]"), "{error}");
        let error =
            read_status_bytes::<v1::PacketV1, _>(&mut Cursor::new(vec![255, 255, 22, 3, 7]), 22)
                .unwrap_err()
                .to_string();
        assert!(
            error.contains("payload expected_id=22 received=1/3"),
            "{error}"
        );
        assert!(error.contains("partial=[07]"), "{error}");
    }

    #[test]
    fn malformed_marker_with_valid_checksum_does_not_panic() {
        // Checksum covers bytes starting at ID, not the marker.
        assert!(v1::PacketV1::status_packet(&[0, 255, 22, 3, 0, 7, 223], 22).is_err());
    }

    #[test]
    fn shifted_header_does_not_consume_payload_or_next_frame() {
        let mut bytes = Cursor::new(vec![255, 255, 0, 22, 17, 0, 255, 255, 23, 17]);
        assert!(read_status_bytes::<v1::PacketV1, _>(&mut bytes, 22).is_err());
        assert_eq!(bytes.position(), 4);
    }

    #[test]
    fn truncated_frames_fail_and_complete_frames_keep_boundaries() {
        for bytes in [vec![255, 255, 22], vec![255, 255, 22, 3, 0]] {
            assert!(read_status_bytes::<v1::PacketV1, _>(&mut Cursor::new(bytes), 22).is_err());
        }
        // ID 22, length 3, no device error, one data byte 7, checksum 223.
        let frame = vec![255, 255, 22, 3, 0, 7, 223];
        let mut stream = Cursor::new([frame.clone(), frame.clone()].concat());
        for expected_position in [7, 14] {
            let data = read_status_bytes::<v1::PacketV1, _>(&mut stream, 22).unwrap();
            assert_eq!(data, frame);
            assert!(v1::PacketV1::status_packet(&data, 22).is_ok());
            assert_eq!(stream.position(), expected_position);
        }
    }

    #[test]
    fn checksum_failure_is_not_accepted_as_feedback() {
        let mut stream = Cursor::new(vec![255, 255, 22, 3, 0, 7, 0]);
        let data = read_status_bytes::<v1::PacketV1, _>(&mut stream, 22).unwrap();
        assert!(v1::PacketV1::status_packet(&data, 22).is_err());
    }

    #[test]
    fn accepts_expected_sender_and_minimum_payload() {
        assert!(validate_v1_header(&[255, 255, 22, 17], 22).is_ok());
        assert!(validate_v1_header(&[255, 255, 22, 2], 22).is_ok());
    }

    #[test]
    fn rejects_recorded_shifted_headers_before_payload_read() {
        // Device journal: an extra zero precedes the ID and shifts the length.
        assert!(validate_v1_header(&[255, 255, 0, 22], 22).is_err());
        assert!(validate_v1_header(&[255, 255, 0, 21], 21).is_err());
    }

    #[test]
    fn rejects_wrong_sender_short_header_and_impossible_length() {
        for bytes in [
            &[255, 255, 21, 17][..],
            &[255, 254, 22, 17],
            &[255, 255, 22, 0],
            &[255, 255, 22, 1],
            &[255, 255, 22],
        ] {
            assert!(validate_v1_header(bytes, 22).is_err());
        }
    }
}

/// Dynamixel Communication Error
#[derive(Debug, Clone, Copy)]
pub enum CommunicationErrorKind {
    /// Incorrect checksum
    ChecksumError,
    /// Could not parse incoherent message
    ParsingError,
    /// Timeout
    TimeoutError,
    /// Incorrect response id - different from sender (sender id, response id)
    IncorrectId(u8, u8),

    /// Operation not supported
    Unsupported,
}
impl fmt::Display for CommunicationErrorKind {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            CommunicationErrorKind::ChecksumError => write!(f, "Checksum error"),
            CommunicationErrorKind::ParsingError => write!(f, "Parsing error"),
            CommunicationErrorKind::TimeoutError => write!(f, "Timeout error"),
            CommunicationErrorKind::IncorrectId(sender_id, resp_id) => {
                write!(f, "Incorrect id ({resp_id} instead of {sender_id})")
            }
            CommunicationErrorKind::Unsupported => write!(f, "Operation not supported"),
        }
    }
}
impl std::error::Error for CommunicationErrorKind {}

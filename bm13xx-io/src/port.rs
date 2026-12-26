//! The UART.

use embedded_io_async::{Error, ErrorKind, Read, Write};

/// A UART that can be read and written at the same time.
///
/// All futures of the two halves must be cancel-safe: if one is dropped before it is ready, no byte
/// may have been taken from the receiver or given to the transmitter. The UARTs of `esp-hal` and
/// `tokio-serial` are; check the documentation of others. Buffered UARTs usually are, plain DMA
/// transfers are not.
pub trait Port {
    /// The receiving half.
    type Rx<'a>: Read
    where
        Self: 'a;
    /// The transmitting half.
    type Tx<'a>: Write
    where
        Self: 'a;

    /// Lend both halves.
    fn split(&mut self) -> (Self::Rx<'_>, Self::Tx<'_>);

    /// Change the baud rate of both directions. Everything written has been flushed before.
    fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind>;
}

/// A [`Port`] from two halves and a function that sets the baud rate of both.
///
/// ```ignore
/// // esp-hal
/// let (rx, tx) = Uart::new(peripherals.UART1, config)?.into_async().split();
/// let port = Halves::new(rx, tx, |rx, tx, baud| {
///     let config = config.with_baudrate(baud);
///     rx.apply_config(&config).and_then(|()| tx.apply_config(&config))
///         .map_err(|_| ErrorKind::InvalidInput)
/// });
/// ```
pub struct Halves<R, W, F> {
    rx: R,
    tx: W,
    set_baud: F,
}

impl<R, W, F> Halves<R, W, F>
where
    F: FnMut(&mut R, &mut W, u32) -> Result<(), ErrorKind>,
{
    /// Put them together.
    pub fn new(rx: R, tx: W, set_baud: F) -> Self {
        Self { rx, tx, set_baud }
    }
}

impl<R, W, F> Port for Halves<R, W, F>
where
    R: Read,
    W: Write,
    F: FnMut(&mut R, &mut W, u32) -> Result<(), ErrorKind>,
{
    type Rx<'a>
        = &'a mut R
    where
        Self: 'a;
    type Tx<'a>
        = &'a mut W
    where
        Self: 'a;

    fn split(&mut self) -> (&mut R, &mut W) {
        (&mut self.rx, &mut self.tx)
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind> {
        (self.set_baud)(&mut self.rx, &mut self.tx, baud)
    }
}

pub(crate) fn kind(error: impl Error) -> ErrorKind {
    error.kind()
}

#[cfg(feature = "tokio-serial")]
pub use serial::SerialPort;

#[cfg(feature = "tokio-serial")]
mod serial {
    use core::future::poll_fn;
    use core::pin::Pin;
    use std::io;
    use std::sync::{Mutex, MutexGuard, PoisonError};

    use embedded_io_async::{ErrorKind, ErrorType, Read, Write};
    use tokio::io::{AsyncRead, AsyncWrite, ReadBuf};
    use tokio_serial::{SerialPort as _, SerialStream};

    use super::Port;

    /// A serial port of the operating system.
    pub struct SerialPort {
        // Both halves need the stream mutably, each only while it is polled.
        stream: Mutex<SerialStream>,
    }

    impl SerialPort {
        /// Use an open port.
        pub fn new(stream: SerialStream) -> Self {
            Self {
                stream: Mutex::new(stream),
            }
        }

        /// Open a port, by name.
        pub fn open(path: &str, baud: u32) -> tokio_serial::Result<Self> {
            Ok(Self::new(SerialStream::open(&tokio_serial::new(
                path, baud,
            ))?))
        }

        /// The stream, for instance to use its control lines.
        pub fn stream(&mut self) -> &mut SerialStream {
            self.stream
                .get_mut()
                .unwrap_or_else(PoisonError::into_inner)
        }
    }

    /// One half of a [`SerialPort`].
    pub struct Half<'a>(&'a Mutex<SerialStream>);

    impl Half<'_> {
        fn stream(&self) -> MutexGuard<'_, SerialStream> {
            self.0.lock().unwrap_or_else(PoisonError::into_inner)
        }
    }

    impl ErrorType for Half<'_> {
        type Error = io::Error;
    }

    impl Read for Half<'_> {
        async fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            poll_fn(|cx| {
                let mut buf = ReadBuf::new(buf);
                let poll = Pin::new(&mut *self.stream()).poll_read(cx, &mut buf);
                poll.map_ok(|()| buf.filled().len())
            })
            .await
        }
    }

    impl Write for Half<'_> {
        async fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            poll_fn(|cx| Pin::new(&mut *self.stream()).poll_write(cx, buf)).await
        }

        async fn flush(&mut self) -> io::Result<()> {
            poll_fn(|cx| Pin::new(&mut *self.stream()).poll_flush(cx)).await
        }
    }

    impl Port for SerialPort {
        type Rx<'a> = Half<'a>;
        type Tx<'a> = Half<'a>;

        fn split(&mut self) -> (Half<'_>, Half<'_>) {
            (Half(&self.stream), Half(&self.stream))
        }

        fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind> {
            let result = self.stream().set_baud_rate(baud);
            result.map_err(|_| ErrorKind::InvalidInput)
        }
    }
}

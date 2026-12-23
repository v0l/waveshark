use cpal::platform::{CustomDevice, CustomStream};
use cpal::traits::{DeviceTrait, StreamTrait};
use cpal::{
    Data, DeviceDescription, DeviceId, Error, ErrorKind, FrameCount, InputCallbackInfo,
    OutputCallbackInfo, SampleFormat, StreamConfig, StreamInstant, SupportedStreamConfig,
    SupportedStreamConfigRange,
};
use std::time::Duration;

#[derive(Clone, PartialEq, Eq, Hash, Debug)]
struct Phantom;

struct NoStream;

impl StreamTrait for NoStream {
    fn play(&self) -> Result<(), Error> {
        Err(gone())
    }
    fn pause(&self) -> Result<(), Error> {
        Err(gone())
    }
    fn buffer_size(&self) -> Result<FrameCount, Error> {
        Err(gone())
    }
    fn now(&self) -> StreamInstant {
        StreamInstant::new(0, 0)
    }
}

fn gone() -> Error {
    Error::new(ErrorKind::DeviceNotAvailable)
}

impl std::fmt::Display for Phantom {
    fn fmt(&self, _: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        Err(std::fmt::Error)
    }
}

impl DeviceTrait for Phantom {
    type SupportedInputConfigs = std::vec::IntoIter<SupportedStreamConfigRange>;
    type SupportedOutputConfigs = std::vec::IntoIter<SupportedStreamConfigRange>;
    type Stream = CustomStream;

    fn description(&self) -> Result<DeviceDescription, Error> {
        Err(gone())
    }
    fn id(&self) -> Result<DeviceId, Error> {
        Err(gone())
    }
    fn supported_input_configs(&self) -> Result<Self::SupportedInputConfigs, Error> {
        Err(gone())
    }
    fn supported_output_configs(&self) -> Result<Self::SupportedOutputConfigs, Error> {
        Err(gone())
    }
    fn default_input_config(&self) -> Result<SupportedStreamConfig, Error> {
        Err(gone())
    }
    fn default_output_config(&self) -> Result<SupportedStreamConfig, Error> {
        Err(gone())
    }
    fn build_input_stream_raw<D, E>(
        &self,
        _: StreamConfig,
        _: SampleFormat,
        _: D,
        _: E,
        _: Option<Duration>,
    ) -> Result<Self::Stream, Error>
    where
        D: FnMut(&Data, &InputCallbackInfo) + Send + 'static,
        E: FnMut(Error) + Send + 'static,
    {
        Err::<NoStream, _>(gone()).map(CustomStream::from_stream)
    }
    fn build_output_stream_raw<D, E>(
        &self,
        _: StreamConfig,
        _: SampleFormat,
        _: D,
        _: E,
        _: Option<Duration>,
    ) -> Result<Self::Stream, Error>
    where
        D: FnMut(&mut Data, &OutputCallbackInfo) + Send + 'static,
        E: FnMut(Error) + Send + 'static,
    {
        Err::<NoStream, _>(gone()).map(CustomStream::from_stream)
    }
}

pub(crate) fn device() -> cpal::Device {
    CustomDevice::from_device(Phantom).into()
}

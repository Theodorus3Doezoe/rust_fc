use super::channel::MotorChannel;

pub struct MotorController<C> {
    channel: C,
    /// `true` = normale draairichting (DShot-commando 7),
    /// `false` = omgekeerd (DShot-commando 8).
    pub normal: bool,
}

impl<C: MotorChannel> MotorController<C> {
    pub fn new(channel: C, normal: bool) -> Self {
        Self { channel, normal }
    }

    pub fn apply(&mut self, throttle: f32) {
        let _ = self.channel.set_throttle(throttle);
    }
    pub fn latest_telemetry(&mut self) -> Option<C::Telemetry> {
        self.channel.latest_telemetry()
    }
    pub fn command(&mut self, cmd: u8) {
        let _ = self.channel.esc_command(cmd);
    }

    pub fn try_recv_raw(&mut self) -> Option<u64> {
        self.channel.try_recv_raw()
    }
}

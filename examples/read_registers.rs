use std::time::Duration;

use clap::Parser;
use strum::IntoEnumIterator;
use ww_bear::{Bus, ConfigRegister, ErrorFlags, StatusRegister};

#[derive(Parser)]
struct Args {
    /// Serial port (e.g. /dev/ttyUSB0)
    port: String,
    /// Motor ID
    #[arg(short, long)]
    id: u8,
    /// Baud rate
    #[arg(short, long, default_value_t = 8_000_000)]
    baud: u32,
}

/// Formats a register's 4 bytes as the type its table entry holds.
fn format_value(bytes: &[u8], is_u32: bool) -> String {
    match <[u8; 4]>::try_from(bytes) {
        Ok(b) if is_u32 => u32::from_le_bytes(b).to_string(),
        Ok(b) => f32::from_le_bytes(b).to_string(),
        Err(_) => format!("{bytes:02x?}"),
    }
}

/// What each flag means, from the BEAR protocol.
const FLAG_MEANINGS: [(ErrorFlags, &str, &str); 7] = [
    (
        ErrorFlags::COMMUNICATION,
        "COMMUNICATION",
        "corrupted packet received (warning, resets itself)",
    ),
    (
        ErrorFlags::OVERHEAT,
        "OVERHEAT",
        "a temperature is over its low limit (warning, resets itself)",
    ),
    (
        ErrorFlags::ABSOLUTE_POSITION,
        "ABSOLUTE_POSITION",
        "error whilst reading the absolute position",
    ),
    (
        ErrorFlags::WATCHDOG_ESTOP,
        "WATCHDOG_ESTOP",
        "watchdog timeout or e-stop (signal, or torque enable 3)",
    ),
    (ErrorFlags::JOINT_LIMIT, "JOINT_LIMIT", "joint limit exceeded"),
    (
        ErrorFlags::HARDWARE,
        "HARDWARE",
        "input voltage out of range or MOSFET driver fault",
    ),
    (
        ErrorFlags::INITIALIZATION,
        "INITIALIZATION",
        "corrupted save file in flash, calibration needed",
    ),
];

fn flag_names(flags: ErrorFlags) -> String {
    if flags.is_empty() {
        return "none".into();
    }
    FLAG_MEANINGS
        .iter()
        .filter(|(f, _, _)| flags.contains(*f))
        .map(|(_, name, _)| *name)
        .collect::<Vec<_>>()
        .join(", ")
}

/// A register line, with the flags its reply carried when there were any.
fn print_line(addr: u8, name: &str, value: &str, flags: ErrorFlags) {
    if flags.is_empty() {
        println!("  {addr:#04x} {name:<16} {value}");
    } else {
        println!("  {addr:#04x} {name:<16} {value}  [flags: {}]", flag_names(flags));
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args = Args::parse();
    let mut bus = Bus::open(&args.port, args.baud)?;

    // The default response timeout is very tight (~1 ms). USB-serial adapters add
    // variable latency, so give replies more headroom to avoid spurious timeouts.
    bus.set_response_timeout_padding(Duration::from_millis(10));

    // Every reply carries the motor's error byte; collect it from all of them, since a flag
    // can come and go between reads.
    let ping_flags = bus.ping(args.id)?.warning;
    let mut seen = ping_flags;

    println!("Config table, motor {}:", args.id);
    for register in ConfigRegister::iter() {
        let is_u32 = matches!(
            register,
            ConfigRegister::Id
                | ConfigRegister::Mode
                | ConfigRegister::BaudRate
                | ConfigRegister::WatchdogTimeout
                | ConfigRegister::ReturnTimeDelay
        );
        match bus.read_config(args.id, register) {
            Ok(r) => {
                seen |= r.warning;
                print_line(
                    register as u8,
                    &register.to_string(),
                    &format_value(r.data, is_u32),
                    r.warning,
                );
            },
            Err(e) => println!(
                "  {:#04x} {:<16} read failed: {e}",
                register as u8,
                register.to_string()
            ),
        }
    }

    println!("Status table, motor {}:", args.id);
    for register in StatusRegister::iter() {
        let is_u32 = register == StatusRegister::TorqueEnable;
        match bus.read_status(args.id, register) {
            Ok(r) => {
                seen |= r.warning;
                print_line(
                    register as u8,
                    &register.to_string(),
                    &format_value(r.data, is_u32),
                    r.warning,
                );
            },
            Err(e) => println!(
                "  {:#04x} {:<16} read failed: {e}",
                register as u8,
                register.to_string()
            ),
        }
    }

    println!("Error flags, motor {}:", args.id);
    println!(
        "  on ping          {:#010b} {}",
        ping_flags.bits(),
        flag_names(ping_flags)
    );
    println!("  on any reply     {:#010b} {}", seen.bits(), flag_names(seen));
    for (flag, name, meaning) in FLAG_MEANINGS {
        if seen.contains(flag) {
            println!("  {name:<18} {meaning}");
        }
    }

    Ok(())
}

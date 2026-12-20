use std::time::Duration;

use clap::Parser;
use strum::IntoEnumIterator;
use ww_bear::{Bus, ConfigRegister, ErrorFlags, StatusRegister};

#[derive(Parser)]
struct Args {
    /// Serial port (e.g. /dev/ttyUSB0)
    port: String,
    /// Motor ID, for the full register dump
    #[arg(short, long, required_unless_present = "ids")]
    id: Option<u8>,
    /// Motor IDs, comma separated, for `--brief`
    #[arg(long, value_delimiter = ',', conflicts_with = "id")]
    ids: Vec<u8>,
    /// One CSV line per motor: position, error flags, voltage, temperatures, torque
    #[arg(long)]
    brief: bool,
    /// With `--brief`, print the CSV header line first
    #[arg(long)]
    header: bool,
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

    if args.brief {
        let ids: Vec<u8> = if args.ids.is_empty() {
            args.id.into_iter().collect()
        } else {
            args.ids.clone()
        };
        if args.header {
            println!("id,ok,pos,flags_bits,flags,voltage,winding_c,powerstage_c,ic_c,torque,error");
        }
        // Reads one status register as f32, returning the value and the reply's flags.
        macro_rules! status_f32 {
            ($id:expr, $reg:expr) => {
                bus.read_status($id, $reg)
                    .map_err(|e| e.to_string())
                    .and_then(|r| {
                        <[u8; 4]>::try_from(r.data)
                            .map(|b| (f32::from_le_bytes(b), r.warning))
                            .map_err(|_| format!("short reply {:02x?}", r.data))
                    })
            };
        }
        for id in ids {
            let result = (|| -> Result<String, String> {
                let mut flags = bus.ping(id).map_err(|e| format!("ping: {e}"))?.warning;
                let (pos, f) = status_f32!(id, StatusRegister::PresentPos)?;
                flags |= f;
                let (volt, f) = status_f32!(id, StatusRegister::InputVoltage)?;
                flags |= f;
                let (wind, f) = status_f32!(id, StatusRegister::WindingTemp)?;
                flags |= f;
                let (stage, f) = status_f32!(id, StatusRegister::PowerstageTemp)?;
                flags |= f;
                let (ic, f) = status_f32!(id, StatusRegister::IcTemp)?;
                flags |= f;
                let torque = bus
                    .read_status(id, StatusRegister::TorqueEnable)
                    .map_err(|e| e.to_string())
                    .map(|r| {
                        flags |= r.warning;
                        format_value(r.data, true)
                    })?;
                Ok(format!(
                    "{id},1,{pos:.6},{},{},{volt:.3},{wind:.1},{stage:.1},{ic:.1},{torque},",
                    flags.bits(),
                    flag_names(flags).replace(", ", "|")
                ))
            })();
            match result {
                Ok(line) => println!("{line}"),
                Err(e) => println!("{id},0,,,,,,,,,{}", e.replace(',', ";")),
            }
        }
        return Ok(());
    }

    let Some(id) = args.id else {
        return Err("--id is needed without --brief".into());
    };

    // Every reply carries the motor's error byte; collect it from all of them, since a flag
    // can come and go between reads.
    let ping_flags = bus.ping(id)?.warning;
    let mut seen = ping_flags;

    println!("Config table, motor {}:", id);
    for register in ConfigRegister::iter() {
        let is_u32 = matches!(
            register,
            ConfigRegister::Id
                | ConfigRegister::Mode
                | ConfigRegister::BaudRate
                | ConfigRegister::WatchdogTimeout
                | ConfigRegister::ReturnTimeDelay
        );
        match bus.read_config(id, register) {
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

    println!("Status table, motor {}:", id);
    for register in StatusRegister::iter() {
        let is_u32 = register == StatusRegister::TorqueEnable;
        match bus.read_status(id, register) {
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

    println!("Error flags, motor {}:", id);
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

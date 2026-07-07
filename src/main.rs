use clap::{Parser, Subcommand};
use serde::Deserialize;
use std::collections::HashMap;
use std::env;
use std::fs;
use std::io::ErrorKind;
use std::net::{TcpStream, ToSocketAddrs};
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Deserialize)]
struct Config {
    local: Option<LocalConfig>,
    #[serde(default)]
    machines: HashMap<String, MachineConfig>,
    ros: Option<RosConfig>,
}

#[derive(Debug, Deserialize)]
struct LocalConfig {
    name: Option<String>,
    ros_domain_id: Option<String>,
}

#[derive(Debug, Deserialize, Clone)]
struct MachineConfig {
    name: Option<String>,
    host: String,
    user: String,
    ros_domain_id: Option<String>,
    ssh_port: Option<u16>,
    setup_cmd: Option<String>,
    isaac_process_keywords: Option<Vec<String>>,
    ports: Option<Vec<u16>>,
}

#[derive(Debug, Deserialize)]
struct RosConfig {
    expected_topics: Option<Vec<String>>,
    timeout_seconds: Option<u64>,
}

#[derive(Parser)]
#[command(name = "isaacctl")]
#[command(about = "Health doctor for local and remote ROS/Isaac systems")]
struct Cli {
    #[arg(short, long, default_value = "config.json")]
    config: PathBuf,

    #[command(subcommand)]
    command: Option<Commands>,
}

#[derive(Subcommand)]
enum Commands {
    Doctor,
    Local,
    Remote { name: String },
    Ros,
    Isaac,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Status {
    Pass,
    Warn,
    Fail,
    Info,
}

struct Check {
    status: Status,
    name: String,
    detail: String,
}

impl Check {
    fn pass(name: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            status: Status::Pass,
            name: name.into(),
            detail: detail.into(),
        }
    }

    fn warn(name: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            status: Status::Warn,
            name: name.into(),
            detail: detail.into(),
        }
    }

    fn fail(name: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            status: Status::Fail,
            name: name.into(),
            detail: detail.into(),
        }
    }

    fn info(name: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            status: Status::Info,
            name: name.into(),
            detail: detail.into(),
        }
    }

    fn print(&self) {
        let label = match self.status {
            Status::Pass => "[PASS]",
            Status::Warn => "[WARN]",
            Status::Fail => "[FAIL]",
            Status::Info => "[INFO]",
        };

        if self.detail.is_empty() {
            println!("{label} {}", self.name);
        } else {
            println!("{label} {}: {}", self.name, self.detail);
        }
    }
}

fn main() {
    let cli = Cli::parse();

    let command = cli.command.unwrap_or(Commands::Doctor);

    let config = match load_config(&cli.config) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Could not load config: {e}");
            eprintln!("Copy config.example.json to config.json and edit it.");
            std::process::exit(2);
        }
    };

    let checks = match command {
        Commands::Doctor => doctor(&config),
        Commands::Local => check_local(&config),
        Commands::Remote { name } => match config.machines.get(&name) {
            Some(machine) => check_remote(&name, machine, config.ros.as_ref()),
            None => vec![Check::fail("remote config", "missing target in config")],
        },
        Commands::Ros => check_ros_consistency(&config),
        Commands::Isaac => check_isaac(&config),
    };

    print_report("Isaac Doctor", &checks);

    if checks.iter().any(|c| matches!(c.status, Status::Fail)) {
        std::process::exit(2);
    }

    if checks.iter().any(|c| matches!(c.status, Status::Warn)) {
        std::process::exit(1);
    }
}

fn load_config(path: &PathBuf) -> Result<Config, String> {
    let raw = fs::read_to_string(path).map_err(|e| e.to_string())?;
    serde_json::from_str(&raw).map_err(|e| e.to_string())
}

fn print_report(title: &str, checks: &[Check]) {
    println!();
    println!("{title}");
    println!("{}", "=".repeat(title.len()));
    println!();

    for check in checks {
        check.print();
    }

    println!();
}

fn doctor(config: &Config) -> Vec<Check> {
    let mut checks = Vec::new();

    checks.extend(check_local(config));
    checks.extend(check_ros_consistency(config));

    if config.machines.is_empty() {
        checks.push(Check::warn("remote config", "no machines configured"));
    } else {
        for (name, machine) in &config.machines {
            checks.extend(check_remote(name, machine, config.ros.as_ref()));
        }
    }

    checks.extend(check_isaac(config));
    checks.extend(advice(&checks));

    checks
}

fn check_local(config: &Config) -> Vec<Check> {
    let mut checks = Vec::new();

    checks.push(Check::pass("local rust binary", "running"));

    if let Some(local) = &config.local {
        if let Some(name) = &local.name {
            checks.push(Check::info("local name", name));
        }

        let expected = local.ros_domain_id.clone().unwrap_or_default();
        let actual = env::var("ROS_DOMAIN_ID").unwrap_or_default();

        if !expected.is_empty() && !actual.is_empty() && expected != actual {
            checks.push(Check::warn(
                "local ROS_DOMAIN_ID mismatch",
                format!("expected {expected}, got {actual}"),
            ));
        } else if !expected.is_empty() && actual.is_empty() {
            checks.push(Check::warn(
                "local ROS_DOMAIN_ID missing",
                format!("expected {expected}"),
            ));
        } else if !expected.is_empty() {
            checks.push(Check::pass("local ROS_DOMAIN_ID", actual));
        } else {
            checks.push(Check::info(
                "local ROS_DOMAIN_ID",
                if actual.is_empty() {
                    "not set".into()
                } else {
                    actual
                },
            ));
        }
    }

    checks.extend(local_command_check(
        "local disk",
        "df",
        &["-h", "."],
        5,
        true,
    ));

    if cfg!(target_os = "macos") {
        checks.extend(local_command_check(
            "local memory",
            "vm_stat",
            &[],
            5,
            false,
        ));
    } else {
        checks.extend(local_command_check(
            "local memory",
            "free",
            &["-h"],
            5,
            false,
        ));
    }

    let ros_timeout = config
        .ros
        .as_ref()
        .and_then(|r| r.timeout_seconds)
        .unwrap_or(4);

    let (code, out) = run_local("ros2", &["topic", "list"], ros_timeout);
    if code == 0 {
        let count = out.lines().filter(|l| !l.trim().is_empty()).count();
        checks.push(Check::pass(
            "local ros2 topics",
            format!("{count} topics visible"),
        ));
        checks.push(expected_topics_check("local", config.ros.as_ref(), &out));
    } else {
        checks.push(Check::warn("local ros2 unavailable or no daemon", out));
    }

    checks
}

fn local_command_check(
    name: &str,
    cmd: &str,
    args: &[&str],
    timeout: u64,
    last_line: bool,
) -> Vec<Check> {
    let (code, out) = run_local(cmd, args, timeout);

    if code == 0 {
        let detail = if last_line {
            out.lines().last().unwrap_or("").to_string()
        } else {
            out.lines().next().unwrap_or("").to_string()
        };
        vec![Check::pass(name, detail)]
    } else {
        vec![Check::warn(name, out)]
    }
}

fn check_remote(name: &str, machine: &MachineConfig, ros: Option<&RosConfig>) -> Vec<Check> {
    let mut checks = Vec::new();

    let display_name = machine.name.as_deref().unwrap_or(name);
    checks.push(Check::info(
        format!("{name} target"),
        format!("{}@{} ({display_name})", machine.user, machine.host),
    ));

    checks.push(ping_check(name, &machine.host));

    if let Some(ports) = &machine.ports {
        for port in ports {
            checks.push(port_check(name, &machine.host, *port));
        }
    }

    let (code, out) = ssh(machine, "echo ok", 8);
    if code != 0 {
        checks.push(Check::fail(format!("{name} ssh"), out));
        return checks;
    }

    checks.push(Check::pass(format!("{name} ssh"), "reachable"));

    let ros_timeout = ros.and_then(|r| r.timeout_seconds).unwrap_or(4);
    let (code, out) = ssh_with_setup(machine, &remote_batch_command(ros_timeout), ros_timeout + 8);
    if code != 0 {
        checks.push(Check::warn(format!("{name} remote checks"), out));
        return checks;
    }

    let sections = parse_sections(&out);

    if let Some(out) = sections.get("system") {
        let detail = out.lines().take(2).collect::<Vec<_>>().join(" | ");
        checks.push(Check::info(format!("{name} system"), detail));
    } else {
        checks.push(Check::warn(
            format!("{name} system"),
            "missing batch output",
        ));
    }

    let expected = machine.ros_domain_id.clone().unwrap_or_default();
    let actual = sections
        .get("ros_domain_id")
        .map(|s| s.trim().to_string())
        .unwrap_or_default();

    if !expected.is_empty() && !actual.is_empty() && expected != actual {
        checks.push(Check::warn(
            format!("{name} ROS_DOMAIN_ID mismatch"),
            format!("expected {expected}, got {actual}"),
        ));
    } else if !expected.is_empty() && actual.is_empty() {
        checks.push(Check::warn(
            format!("{name} ROS_DOMAIN_ID missing"),
            format!("expected {expected}"),
        ));
    } else if !expected.is_empty() {
        checks.push(Check::pass(format!("{name} ROS_DOMAIN_ID"), actual));
    } else {
        checks.push(Check::info(
            format!("{name} ROS_DOMAIN_ID"),
            if actual.is_empty() {
                "not set".into()
            } else {
                actual
            },
        ));
    }

    checks.push(section_check(name, "disk", &sections));

    checks.push(section_check(name, "memory", &sections));

    let gpu_out = sections.get("gpu").map(String::as_str).unwrap_or("");
    if gpu_out.trim().is_empty() {
        checks.push(Check::info(
            format!("{name} NVIDIA GPU"),
            "nvidia-smi not found or no NVIDIA GPU visible",
        ));
    } else {
        checks.push(Check::pass(
            format!("{name} NVIDIA GPU"),
            gpu_out.lines().next().unwrap_or("detected"),
        ));
    }

    let tegrastats_out = sections.get("tegrastats").map(String::as_str).unwrap_or("");
    if tegrastats_out.trim().is_empty() {
        checks.push(Check::info(format!("{name} tegrastats"), "not available"));
    } else {
        checks.push(Check::pass(
            format!("{name} tegrastats"),
            tegrastats_out.lines().next().unwrap_or("available"),
        ));
    }

    let ros_out = sections.get("ros_topics").map(String::as_str).unwrap_or("");
    if ros_out.trim().is_empty() {
        checks.push(Check::warn(
            format!("{name} ros2 topics"),
            "no topics visible or ros2 unavailable",
        ));
    } else {
        let count = ros_out.lines().filter(|l| !l.trim().is_empty()).count();
        checks.push(Check::pass(
            format!("{name} ros2 topics"),
            format!("{count} topics visible"),
        ));
        checks.push(expected_topics_check(name, ros, ros_out));
    }

    checks
}

fn check_ros_consistency(config: &Config) -> Vec<Check> {
    let mut checks = Vec::new();

    let local = config
        .local
        .as_ref()
        .and_then(|l| l.ros_domain_id.clone())
        .unwrap_or_default();

    let mut values = vec![("local".to_string(), local.clone())];
    values.extend(config.machines.iter().map(|(name, machine)| {
        (
            name.clone(),
            machine.ros_domain_id.clone().unwrap_or_default(),
        )
    }));

    let non_empty: Vec<&String> = values
        .iter()
        .map(|(_, v)| v)
        .filter(|v| !v.is_empty())
        .collect();
    let all_same = non_empty.windows(2).all(|w| w[0] == w[1]);

    if non_empty.is_empty() {
        checks.push(Check::info(
            "configured ROS_DOMAIN_ID consistency",
            "none configured",
        ));
    } else if all_same {
        checks.push(Check::pass(
            "configured ROS_DOMAIN_ID consistency",
            format!("all configured as {}", non_empty[0]),
        ));
    } else {
        checks.push(Check::warn(
            "configured ROS_DOMAIN_ID consistency",
            format!("{:?}", values),
        ));
    }

    if let Some(ros) = &config.ros {
        if let Some(topics) = &ros.expected_topics {
            checks.push(Check::info("expected ROS topics", topics.join(", ")));
        }
    }

    checks
}

fn check_isaac(config: &Config) -> Vec<Check> {
    let mut checks = Vec::new();

    let isaac_hosts: Vec<(&String, &MachineConfig)> = config
        .machines
        .iter()
        .filter(|(_, machine)| {
            machine
                .isaac_process_keywords
                .as_ref()
                .is_some_and(|keywords| !keywords.is_empty())
        })
        .collect();

    if isaac_hosts.is_empty() {
        return vec![Check::info(
            "Isaac host config",
            "no machine has isaac_process_keywords configured",
        )];
    }

    for (name, machine) in isaac_hosts {
        let (code, out) = ssh(machine, "echo ok", 8);
        if code != 0 {
            checks.push(Check::fail(format!("{name} ssh"), out));
            continue;
        }

        let keywords = machine
            .isaac_process_keywords
            .clone()
            .unwrap_or_else(|| vec!["isaac-sim".to_string(), "kit".to_string()]);

        let expr = keywords
            .iter()
            .map(|k| format!("pgrep -af {}", shell_quote(k)))
            .collect::<Vec<_>>()
            .join(" || ");

        let (_, out) = ssh(machine, &format!("{expr} || true"), 8);

        if out.trim().is_empty() {
            checks.push(Check::warn(
                format!("{name} Isaac process"),
                format!("not found using keywords {:?}", keywords),
            ));
        } else {
            checks.push(Check::pass(
                format!("{name} Isaac process"),
                out.lines().next().unwrap_or("running"),
            ));
        }
    }

    checks
}

fn advice(checks: &[Check]) -> Vec<Check> {
    let combined = checks
        .iter()
        .map(|c| format!("{} {}", c.name.to_lowercase(), c.detail.to_lowercase()))
        .collect::<Vec<_>>()
        .join(" ");

    let mut tips = Vec::new();

    if combined.contains("ros_domain_id mismatch") || combined.contains("ros_domain_id missing") {
        tips.push(Check::info(
            "doctor advice",
            "set the same ROS_DOMAIN_ID on every ROS participant",
        ));
    }

    if combined.contains("no topics visible") {
        tips.push(Check::info(
            "doctor advice",
            "confirm Isaac Sim ROS 2 bridge is enabled and DDS discovery is not blocked",
        ));
    }

    if combined.contains("isaac sim process") && combined.contains("not found") {
        tips.push(Check::info(
            "doctor advice",
            "start Isaac Sim on the GPU host or update isaac_process_keywords in config.json",
        ));
    }

    tips
}

fn ping_check(name: &str, host: &str) -> Check {
    let args = if cfg!(target_os = "macos") {
        vec!["-c", "1", "-t", "2", host]
    } else {
        vec!["-c", "1", "-W", "1", host]
    };
    let (code, out) = run_local("ping", &args, 5);

    if code == 0 {
        Check::pass(format!("{name} ping"), host)
    } else {
        Check::fail(
            format!("{name} ping"),
            out.lines().last().unwrap_or("unreachable"),
        )
    }
}

fn port_check(name: &str, host: &str, port: u16) -> Check {
    let addr = format!("{host}:{port}");

    let Ok(mut addrs) = addr.to_socket_addrs() else {
        return Check::warn(format!("{name} port {port}"), "could not resolve address");
    };

    let Some(addr) = addrs.next() else {
        return Check::warn(format!("{name} port {port}"), "no socket address");
    };

    match TcpStream::connect_timeout(&addr, Duration::from_millis(1500)) {
        Ok(_) => Check::pass(format!("{name} port {port}"), "open"),
        Err(e) => Check::warn(
            format!("{name} port {port}"),
            format!("not reachable ({e})"),
        ),
    }
}

fn ssh(machine: &MachineConfig, remote_cmd: &str, timeout_seconds: u64) -> (i32, String) {
    ssh_inner(machine, remote_cmd, timeout_seconds, false)
}

fn ssh_with_setup(
    machine: &MachineConfig,
    remote_cmd: &str,
    timeout_seconds: u64,
) -> (i32, String) {
    ssh_inner(machine, remote_cmd, timeout_seconds, true)
}

fn ssh_inner(
    machine: &MachineConfig,
    remote_cmd: &str,
    timeout_seconds: u64,
    with_setup: bool,
) -> (i32, String) {
    let target = format!("{}@{}", machine.user, machine.host);
    let port = machine.ssh_port.unwrap_or(22).to_string();
    let shell_cmd = if with_setup {
        format!("{}{}", setup_prefix(machine), remote_cmd)
    } else {
        remote_cmd.to_string()
    };
    let remote = format!("bash -lc {}", shell_quote(&shell_cmd));

    run_local(
        "ssh",
        &[
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=4",
            "-p",
            &port,
            &target,
            &remote,
        ],
        timeout_seconds,
    )
}

fn run_local(cmd: &str, args: &[&str], timeout_seconds: u64) -> (i32, String) {
    let mut child = match Command::new(cmd)
        .args(args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(child) => child,
        Err(e) => return (127, e.to_string()),
    };

    let deadline = Instant::now() + Duration::from_secs(timeout_seconds);

    loop {
        match child.try_wait() {
            Ok(Some(_)) => {
                return match child.wait_with_output() {
                    Ok(output) => output_result(output),
                    Err(e) => (1, e.to_string()),
                };
            }
            Ok(None) => {
                if Instant::now() >= deadline {
                    let _ = child.kill();
                    let output = child.wait_with_output();
                    return match output {
                        Ok(output) => {
                            let mut result = output_result(output);
                            if result.1.is_empty() {
                                result.1 = format!("timed out after {timeout_seconds}s");
                            } else {
                                result
                                    .1
                                    .push_str(&format!("\ntimed out after {timeout_seconds}s"));
                            }
                            result.0 = 124;
                            result
                        }
                        Err(e) if e.kind() == ErrorKind::InvalidInput => {
                            (124, format!("timed out after {timeout_seconds}s"))
                        }
                        Err(e) => (124, format!("timed out after {timeout_seconds}s ({e})")),
                    };
                }
                thread::sleep(Duration::from_millis(50));
            }
            Err(e) => return (1, e.to_string()),
        }
    }
}

fn output_result(output: std::process::Output) -> (i32, String) {
    let mut text = String::new();
    text.push_str(&String::from_utf8_lossy(&output.stdout));
    text.push_str(&String::from_utf8_lossy(&output.stderr));

    let code = output.status.code().unwrap_or(1);
    (code, text.trim().to_string())
}

fn shell_quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "'\\''"))
}

fn setup_prefix(machine: &MachineConfig) -> String {
    machine
        .setup_cmd
        .as_ref()
        .map(|cmd| format!("{cmd}; "))
        .unwrap_or_default()
}

fn remote_batch_command(ros_timeout: u64) -> String {
    format!(
        r#"
section() {{ printf '\n__ISAACCTL_SECTION__ %s\n' "$1"; }}
section system
hostname
uname -a
section ros_domain_id
printenv ROS_DOMAIN_ID || true
section disk
df -h / | tail -1
section memory
free -h | sed -n '2p'
section gpu
command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu,temperature.gpu --format=csv,noheader || true
section tegrastats
command -v tegrastats >/dev/null 2>&1 && timeout 2 tegrastats || true
section ros_topics
command -v ros2 >/dev/null 2>&1 && timeout {ros_timeout} ros2 topic list || true
"#
    )
}

fn parse_sections(out: &str) -> HashMap<String, String> {
    let mut sections = HashMap::new();
    let mut current: Option<String> = None;
    let mut body = Vec::new();

    for line in out.lines() {
        if let Some(name) = line.strip_prefix("__ISAACCTL_SECTION__ ") {
            if let Some(prev) = current.replace(name.trim().to_string()) {
                sections.insert(prev, body.join("\n").trim().to_string());
                body.clear();
            }
        } else if current.is_some() {
            body.push(line);
        }
    }

    if let Some(prev) = current {
        sections.insert(prev, body.join("\n").trim().to_string());
    }

    sections
}

fn section_check(name: &str, section: &str, sections: &HashMap<String, String>) -> Check {
    match sections.get(section).filter(|s| !s.trim().is_empty()) {
        Some(out) => Check::pass(format!("{name} {section}"), out),
        None => Check::warn(format!("{name} {section}"), "missing batch output"),
    }
}

fn expected_topics_check(name: &str, ros: Option<&RosConfig>, topic_output: &str) -> Check {
    let Some(expected) = ros.and_then(|r| r.expected_topics.as_ref()) else {
        return Check::info(format!("{name} expected ROS topics"), "none configured");
    };

    if expected.is_empty() {
        return Check::info(format!("{name} expected ROS topics"), "none configured");
    }

    let actual: std::collections::HashSet<&str> = topic_output
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect();
    let missing: Vec<&String> = expected
        .iter()
        .filter(|topic| !actual.contains(topic.as_str()))
        .collect();

    if missing.is_empty() {
        Check::pass(
            format!("{name} expected ROS topics"),
            format!("all {} visible", expected.len()),
        )
    } else {
        Check::warn(
            format!("{name} expected ROS topics missing"),
            missing
                .iter()
                .map(|topic| topic.as_str())
                .collect::<Vec<_>>()
                .join(", "),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config_with_domains(
        local: Option<&str>,
        remote_a: Option<&str>,
        remote_b: Option<&str>,
    ) -> Config {
        let mut machines = HashMap::new();
        if let Some(ros_domain_id) = remote_a {
            machines.insert("remote-a".to_string(), machine_with_domain(ros_domain_id));
        }
        if let Some(ros_domain_id) = remote_b {
            machines.insert("remote-b".to_string(), machine_with_domain(ros_domain_id));
        }

        Config {
            local: local.map(|ros_domain_id| LocalConfig {
                name: None,
                ros_domain_id: Some(ros_domain_id.to_string()),
            }),
            machines,
            ros: None,
        }
    }

    fn machine_with_domain(ros_domain_id: &str) -> MachineConfig {
        MachineConfig {
            name: None,
            host: "127.0.0.1".to_string(),
            user: "user".to_string(),
            ros_domain_id: Some(ros_domain_id.to_string()),
            ssh_port: None,
            setup_cmd: None,
            isaac_process_keywords: None,
            ports: None,
        }
    }

    #[test]
    fn ros_consistency_passes_when_all_configured_values_match() {
        let config = config_with_domains(Some("42"), Some("42"), Some("42"));
        let checks = check_ros_consistency(&config);

        assert_eq!(checks[0].status, Status::Pass);
        assert_eq!(checks[0].detail, "all configured as 42");
    }

    #[test]
    fn ros_consistency_warns_on_mismatch() {
        let config = config_with_domains(Some("42"), Some("43"), Some("42"));
        let checks = check_ros_consistency(&config);

        assert_eq!(checks[0].status, Status::Warn);
    }

    #[test]
    fn ros_consistency_is_info_when_nothing_is_configured() {
        let config = Config {
            local: None,
            machines: HashMap::new(),
            ros: None,
        };
        let checks = check_ros_consistency(&config);

        assert_eq!(checks[0].status, Status::Info);
        assert_eq!(checks[0].detail, "none configured");
    }

    #[test]
    fn expected_topics_pass_when_all_are_visible() {
        let ros = RosConfig {
            expected_topics: Some(vec!["/clock".to_string(), "/tf".to_string()]),
            timeout_seconds: None,
        };

        let check = expected_topics_check("local", Some(&ros), "/clock\n/tf\n");

        assert_eq!(check.status, Status::Pass);
    }

    #[test]
    fn expected_topics_warn_with_missing_topics() {
        let ros = RosConfig {
            expected_topics: Some(vec![
                "/clock".to_string(),
                "/tf".to_string(),
                "/tf_static".to_string(),
            ]),
            timeout_seconds: None,
        };

        let check = expected_topics_check("local", Some(&ros), "/clock\n");

        assert_eq!(check.status, Status::Warn);
        assert_eq!(check.detail, "/tf, /tf_static");
    }

    #[test]
    fn advice_matches_known_failure_keywords() {
        let checks = vec![
            Check::warn("local ROS_DOMAIN_ID missing", "expected 42"),
            Check::warn("local ros2 topics", "no topics visible or ros2 unavailable"),
            Check::warn("Isaac Sim process", "not found using keywords [\"kit\"]"),
        ];

        let tips = advice(&checks);

        assert_eq!(tips.len(), 3);
    }

    #[test]
    fn shell_quote_handles_embedded_single_quote() {
        assert_eq!(shell_quote("kit's app"), "'kit'\\''s app'");
    }

    #[test]
    fn parse_sections_splits_remote_batch_output() {
        let sections = parse_sections(
            "__ISAACCTL_SECTION__ system\nhost\nlinux\n__ISAACCTL_SECTION__ disk\n/dev/root 1G\n",
        );

        assert_eq!(sections.get("system").unwrap(), "host\nlinux");
        assert_eq!(sections.get("disk").unwrap(), "/dev/root 1G");
    }
}

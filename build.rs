use std::fmt::Write as _;

/// The sim's boards are the files the images are built from: every board
/// config of osc-board-config, mirrored and listed in `BOARD_FILES`. The
/// simulated servo is the Rev 2A dev board, mirrored as `DEV_V006`; every
/// other file as `<BOARD>_<REV>` (`osc-sg90-v006` 1A -> `SG90_V006_1A`).
fn main() {
    let out_dir = std::env::var("OUT_DIR").unwrap();

    let mut out = String::new();
    let mut list = String::from(
        "/// Every servo board config, as its mirror seeds it.\n\
         pub const BOARD_FILES: &[BoardFile] = &[\n",
    );
    for f in osc_board_config::BOARD_FILES {
        let board = f
            .board
            .strip_prefix("osc-")
            .unwrap_or(f.board)
            .to_uppercase()
            .replace('-', "_");
        let sim = (f.board, f.revision) == ("osc-dev-v006", "2A");
        let prefix = if sim {
            board
        } else {
            format!("{board}_{}", f.revision)
        };
        let mirror = osc_board_spec::sim_mirror(f.text, f.file, &prefix).unwrap_or_else(|e| {
            eprintln!("{}/{e}", f.board);
            std::process::exit(1)
        });
        let name = format!("{}/{}", f.board, f.revision);
        // The sim's board at the top; every other file in a module of its
        // own, read through `BOARD_FILES` only.
        let path = if sim {
            out.push_str(&mirror);
            String::new()
        } else {
            let module = prefix.to_lowercase();
            let _ = writeln!(
                out,
                "/// {name}.\n#[allow(dead_code)]\npub mod {module} {{\n{mirror}\n}}"
            );
            format!("{module}::")
        };
        out.push('\n');
        let _ = writeln!(
            list,
            "    BoardFile {{ name: {name:?}, sense: {path}{prefix}_SENSE, \
             defaults: {path}{prefix}_DEFAULTS, protection: {path}{prefix}_PROTECTION, \
             i_settle_gain: {path}{prefix}_I_SETTLE_GAIN, board: {path}{prefix}_BOARD }},"
        );
    }
    list.push_str("];\n");
    out.push_str(&list);
    std::fs::write(format!("{out_dir}/board_files.rs"), out).expect("write board_files.rs");
}

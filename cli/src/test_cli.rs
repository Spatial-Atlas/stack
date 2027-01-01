//! Verify argument parsing independently of command execution and host tools.

use super::*;

/// Check both spellings and positions of the global verbosity flag.
#[test]
fn accepts_verbose_before_or_after_the_subcommand() {
    // Global options must parse identically on either side of the subcommand.
    for flag in ["-v", "--verbose"] {
        assert!(
            Cli::try_parse_from(["sa", flag, "host", "init"])
                .unwrap()
                .verbose
        );
        assert!(
            Cli::try_parse_from(["sa", "host", "init", flag])
                .unwrap()
                .verbose
        );
    }
}

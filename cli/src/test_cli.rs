use super::*;

/// Check both spellings and positions of the global verbosity flag.
#[test]
fn accepts_verbose_before_or_after_the_subcommand() {
    for flag in ["-v", "--verbose"] {
        assert!(Cli::try_parse_from(["sa", flag, "init"]).unwrap().verbose);
        assert!(Cli::try_parse_from(["sa", "init", flag]).unwrap().verbose);
    }
}

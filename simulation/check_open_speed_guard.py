"""Compatibility entry point for the current Open speed/short-turn checks.

The operator's 1.5 m no-braking rule supersedes the earlier fixed-boundary
speed assertions. The source-backed regression lives in check_open_short_turns.
"""
import review_open_challenge_20261027 as audit
from check_open_short_turns import check


if __name__ == '__main__':
    audit.main(check, run_legacy=False)

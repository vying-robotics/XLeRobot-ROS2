from ament_pep257.main import main
import pytest

# Docstring summaries may wrap onto 4-space indented lines (as ament_flake8.ini at the repository root)
EXCEPTIONS = ["--add-ignore", "D205", "D208", "D209", "D213"]


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257() -> None:
    rc = main(argv=[".", "test", *EXCEPTIONS, "--exclude", "xlerobot_driver/hardware"])   # bundled upstream classes
    assert rc == 0, "Found code style errors / warnings"

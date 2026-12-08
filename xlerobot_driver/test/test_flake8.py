from pathlib import Path

from ament_flake8.main import main_with_errors
import pytest

# Shared settings: ament_flake8.ini at the repository root
# (missing, e.g. package outside its repo: ament defaults, and this test reports the difference)
CONFIG = next((str(d / "ament_flake8.ini") for d in Path(__file__).resolve().parents
               if (d / "ament_flake8.ini").is_file()), None)


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8() -> None:
    # Bundled upstream XLeRobot robot classes (NOTICE) are kept as upstream wrote them
    args = [*(["--config", CONFIG] if CONFIG else []), "--exclude", "xlerobot_driver/hardware"]
    rc, errors = main_with_errors(argv=args)
    assert rc == 0, f"Found {len(errors)} code style errors / warnings:\n" + "\n".join(errors)

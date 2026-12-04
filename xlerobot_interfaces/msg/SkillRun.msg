# Latched status of skill runner, for UI and logs (/skills/run_status)
string skill
string phase            # idle | checking | running | confirming | resetting
string outcome          # last run's outcome, empty while running
float32 elapsed_s
builtin_interfaces/Time stamp


setup:
	uv venv
	uv pip install pyserial pandas matplotlib

plot:
	uv run python scripts/motor_plot.py $(FILE)

metrics:
	uv run python scripts/motor_metrics.py $(FILE)

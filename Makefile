.PHONY: report check test clean

PYTHON ?= python3

report:
	$(PYTHON) tools/analyze.py

check:
	$(PYTHON) tools/check_repo.py

test:
	bash -c 'source /opt/ros/humble/setup.bash; [ -f "$$HOME/ws_offboard_control/install/setup.bash" ] && source "$$HOME/ws_offboard_control/install/setup.bash"; colcon build --base-paths gateway --build-base .colcon_test/build --install-base .colcon_test/install --packages-select gateway && .colcon_test/build/gateway/test_gateway_fsm'

clean:
	rm -f results/summary.csv docs/figures/*.png docs/tables/*.md
	rm -rf .colcon_test

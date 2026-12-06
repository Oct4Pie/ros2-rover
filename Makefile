IMAGE ?= ros2-rover:jazzy
PLATFORM ?= linux/arm64
DEMO_CONTAINER ?= ros2-rover-demo-$(shell pwd | cksum | cut -d ' ' -f 1)
export BAG ?=
DOCKER_RUN = docker run --rm --platform $(PLATFORM) -v "$(CURDIR):/ws"

.PHONY: image build lint format test demo shell record vcan-module demo-name
image:
	docker build --platform $(PLATFORM) -t $(IMAGE) .

build: image
	$(DOCKER_RUN) $(IMAGE) colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

lint: image
	$(DOCKER_RUN) $(IMAGE) scripts/lint.sh

format: image
	$(DOCKER_RUN) $(IMAGE) scripts/lint.sh --fix

vcan-module: image
	@if ! docker run --rm --platform $(PLATFORM) --cap-add=NET_ADMIN $(IMAGE) ip link add rovercan-probe type vcan; then \
		docker run --rm --platform $(PLATFORM) --cap-add=SYS_MODULE \
		--mount type=bind,source=/lib/modules,target=/lib/modules,readonly $(IMAGE) /usr/local/bin/rover-load-vcan; \
	fi

test: build vcan-module
	$(DOCKER_RUN) --init --env TINI_KILL_PROCESS_GROUP=1 --cap-add=NET_ADMIN $(IMAGE) \
		scripts/test-in-container.sh

demo: build
	$(DOCKER_RUN) --init --env TINI_KILL_PROCESS_GROUP=1 --name $(DEMO_CONTAINER) $(IMAGE) \
		xvfb-run -a -s '-screen 0 1280x720x24' ros2 launch rover_bringup sim.launch.py patrol:=true

shell: build
	$(DOCKER_RUN) -it $(IMAGE) bash

demo-name:
	@printf '%s\n' "$(DEMO_CONTAINER)"

record:
	docker exec -it "$(DEMO_CONTAINER)" rover-entrypoint scripts/record-bag.sh "$$BAG"

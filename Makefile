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

test: image vcan-module
	scripts/run-workspace.sh $(PLATFORM) $(IMAGE) test

demo: image
	scripts/run-workspace.sh $(PLATFORM) $(IMAGE) demo "$(DEMO_CONTAINER)"

shell: build
	$(DOCKER_RUN) -it $(IMAGE) bash

demo-name:
	@printf '%s\n' "$(DEMO_CONTAINER)"

record:
	scripts/record-demo.sh "$(DEMO_CONTAINER)" "$$BAG"

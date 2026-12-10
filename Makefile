SHELL := /bin/bash
SETUP = source /opt/ros/jazzy/setup.bash && source install/setup.bash
BLOCK_X ?= 2.3
WORKER_X ?= 1.1
WORKER_Y ?= 1.3

.PHONY: all build ontology sim deliver block unblock block-restricted unblock-restricted spawn-worker remove-worker move-worker-out move-worker-in clean-sim

all: build sim

ontology:
	java -jar ontology/robot.jar merge \
	  --input ontology/ERAS-TLO-owl-manchester-axioms.owl \
	  --input ontology/ERAS-NEP-owl-manchester-axioms.owl \
	  --input ontology/ERAS-EWHR-owl-manchester-axioms2.owl \
	  --input ontology/ERAS-EWHR-M0-instance-model.owl \
	  --output ontology/EWHR_integrated_new.owl

build: ontology
	python3 scripts/make_layout.py
	source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

sim: clean-sim
	$(SETUP) && ros2 launch startover_empty launch_sim.launch.py

deliver:
	$(SETUP) && ros2 topic pub --once -w 1 /delivery_command std_msgs/msg/String "{data: deliver}"

# usage: $(call spawn,name,x,y)   $(call remove,name)
spawn = $(SETUP) && ros2 run ros_gz_sim create -world delivery -name $(1) \
	  -file models/blocker/model.sdf -x $(2) -y $(3) -z 0.175
remove = gz service -s /world/delivery/remove --reqtype gz.msgs.Entity \
	  --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "$(1)" type: MODEL'

block:
	$(call spawn,blocker,$(BLOCK_X),0.0)

unblock:
	$(call remove,blocker)

block-restricted:
	$(call spawn,blocker_restricted,1.6,1.3)

unblock-restricted:
	$(call remove,blocker_restricted)

spawn-worker:
	$(SETUP) && ros2 run ros_gz_sim create -world delivery -name worker \
	  -file models/worker/model.sdf -x $(WORKER_X) -y $(WORKER_Y) -z 0.0

remove-worker:
	$(call remove,worker)

move-worker-out:
	gz service -s /world/delivery/set_pose --reqtype gz.msgs.Pose \
	  --reptype gz.msgs.Boolean --timeout 3000 \
	  --req 'name: "worker" position: {x: $(WORKER_X) y: 2.2 z: 0.0}'

move-worker-in:
	gz service -s /world/delivery/set_pose --reqtype gz.msgs.Pose \
	  --reptype gz.msgs.Boolean --timeout 3000 \
	  --req 'name: "worker" position: {x: $(WORKER_X) y: $(WORKER_Y) z: 0.0}'

# Only stops the simulator, Nav2 and this package, not every python3
clean-sim:
	-@pkill -9 -f "[r]os2 launch startover_empty"
	-@pkill -9 -f "[g]z sim"
	-@pkill -9 -f "[r]viz2 "
	-@pkill -9 -f "[p]arameter_bridge"
	-@pkill -9 -f "[r]obot_state_publisher"
	-@pkill -9 -f "[s]tatic_transform_publisher"
	-@pkill -9 -f "/opt/ros/jazzy/lib/[n]av2_"
	-@pkill -9 -f "/opt/ros/jazzy/lib/[o]pennav"
	-@pkill -9 -f "[l]ib/startover_empty/"

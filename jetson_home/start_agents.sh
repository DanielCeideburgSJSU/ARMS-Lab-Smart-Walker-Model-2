#!/bin/bash
docker rm -f agent_motor agent_loadcell 2>/dev/null
docker run -d --rm --name agent_motor --device=/dev/walker_motor --net=host microros/micro-ros-agent:jazzy serial --dev /dev/walker_motor -b 115200
docker run -d --rm --name agent_loadcell --device=/dev/walker_loadcell --net=host microros/micro-ros-agent:jazzy serial --dev /dev/walker_loadcell -b 115200
echo "Agents started. Now press EN on both ESP32s."

#!/bin/bash
set -e

# Fast DDS super-client profile, so that ros2 CLI tools see every node registered on the discovery server.
# Fast DDS 3 (Lyrical) format: the server list holds plain locators (RemoteServer/prefix were removed),
# and FASTRTPS_DEFAULT_PROFILES_FILE is deprecated in favour of FASTDDS_DEFAULT_PROFILES_FILE.
PROFILES_FILE=${FASTDDS_DEFAULT_PROFILES_FILE:-${FASTRTPS_DEFAULT_PROFILES_FILE:-}}
if [ -n "$PROFILES_FILE" ] && [ -n "${ROS_DISCOVERY_SERVER:-}" ]; then
    cat > "$PROFILES_FILE" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<dds xmlns="http://www.eprosima.com">
    <profiles>
        <participant profile_name="super_client_profile" is_default_profile="true">
            <rtps>
                <builtin>
                    <discovery_config>
                        <discoveryProtocol>SUPER_CLIENT</discoveryProtocol>
                        <discoveryServersList>
                            <locator>
                                <udpv4>
                                    <address>${ROS_DISCOVERY_SERVER%:*}</address>
                                    <port>${ROS_DISCOVERY_SERVER##*:}</port>
                                </udpv4>
                            </locator>
                        </discoveryServersList>
                    </discovery_config>
                </builtin>
            </rtps>
        </participant>
    </profiles>
</dds>
EOF
fi

source /root/setup.bash
exec "$@"

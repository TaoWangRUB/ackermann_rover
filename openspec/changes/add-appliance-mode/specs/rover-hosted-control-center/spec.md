## ADDED Requirements

### Requirement: Control Center on the rover
`scripts/install_rover_control_center.sh` SHALL set up the MQTT broker, InfluxDB and the Control Center page on the rover as the unit `rover-control-center.service`, which starts at boot without a network and pulls or builds nothing at start. The broker and InfluxDB SHALL listen on localhost only. The containers SHALL have a lower CPU weight than the robot stack, a memory limit each and capped logs. The rover's own history SHALL be kept for a limited time (default 14 days).

#### Scenario: Boot without internet
- **WHEN** the rover boots where it knows no network
- **THEN** the broker, InfluxDB and the page SHALL start from the installed images

#### Scenario: Broker port from outside
- **WHEN** a device on a network the rover joined connects to port 1883 of the rover
- **THEN** the connection SHALL be refused

### Requirement: Page addresses on the rover
The page on the rover SHALL listen on localhost, the tailnet address and the address of the rover's own network (10.43.0.1), unless the installer is given other addresses. The installer SHALL refuse an address that means every interface, a host name, and an address other than 10.43.0.1 that a Wi-Fi or Ethernet interface of the rover holds at that time. The page SHALL answer on an address that appears after the start without a restart.

#### Scenario: Every address
- **WHEN** the installer is run with `--page-hosts=0.0.0.0`
- **THEN** it SHALL stop with an error and change nothing

#### Scenario: Access point comes up later
- **WHEN** the rover's own network starts after the page
- **THEN** the page SHALL answer on 10.43.0.1:8080 without a restart

### Requirement: Mirror to a second Control Center
With `--mirror-host` the rover's broker SHALL connect out to the broker of a second Control Center whenever that one is reachable, and SHALL keep trying while it is not. It SHALL send health, alerts and command answers out, and take the command topics in, each named one by one. No topic SHALL go both ways. A command given at the second Control Center while the rover was unreachable SHALL NOT be delivered later. Without `--mirror-host` there SHALL be no mirror.

#### Scenario: Away from home
- **WHEN** the second Control Center cannot be reached
- **THEN** the page on the rover SHALL work as before, and the bridge SHALL keep trying

#### Scenario: Link returns
- **GIVEN** an arm command was given at the second Control Center while the link was down
- **WHEN** the link returns
- **THEN** the rover SHALL NOT receive that command

### Requirement: Switching the rover's units to the local broker
The installer SHALL point the rover's units at the broker on the rover only while that broker answers, SHALL keep the settings file as it was before, and SHALL put the previous broker back on `--uninstall`. `--dry-run` SHALL show every file and command and change nothing.

#### Scenario: Broker not running
- **WHEN** the installer runs without `--now` and no local broker answers
- **THEN** the units SHALL keep their broker, and the installer SHALL say so

#### Scenario: Uninstall
- **WHEN** the installer runs with `--uninstall`
- **THEN** the units SHALL be set to the broker from before the installation

### Requirement: Wi-Fi modes
The unit `rover-network.service` SHALL manage the rover's Wi-Fi card in one of three modes. The rover's own network (access point, WPA2, 10.43.0.1/24) uses the same card and replaces the connection to a known Wi-Fi network while it is up.

- `rover`: the rover's own network is up.
- `home`: the rover's own network is down and the rover joins known networks.
- `auto` (default): the rover stays on a known network; without one for 60 s it SHALL start its own network, up to 60 s later while a connection is being made.

The mode SHALL survive a reboot.

#### Scenario: No known network
- **WHEN** the mode is `auto` and the rover has had no Wi-Fi connection for 60 s
- **THEN** the rover SHALL start its own network

#### Scenario: Connected at home
- **WHEN** the mode is `auto` and the rover is connected to a known network
- **THEN** nothing SHALL be switched

### Requirement: Looking for known networks from the rover's own network
In mode `auto`, on its own network, the rover SHALL look for known networks by itself only when its network has been up for at least 300 s, no device has been joined for 120 s, and a vehicle state not older than 5 s says disarmed. It SHALL look for 45 s, up to 30 s more while a connection is being made, and then start its own network again if none connected. A request for `auto` that is not refused SHALL make the rover leave its own network at once, also while a device is joined. When the vehicle is armed during the search, its own network SHALL come back at once.

#### Scenario: Phone joined
- **WHEN** a device is joined to the rover's own network
- **THEN** the rover SHALL NOT leave it by itself

#### Scenario: Vehicle state missing
- **WHEN** the vehicle state is missing or older than 5 s
- **THEN** the rover SHALL NOT leave its own network by itself

### Requirement: A Wi-Fi switch that does not work out is taken back
After a request that starts the rover's own network, the rover SHALL go back to the mode before when no device reaches it through that network within 180 s. After a request that leaves its own network, the rover SHALL go back and start its own network again when no known network connects within 90 s. When its own network does not start after a request, the rover SHALL go back at once. An unconfirmed switch SHALL be watched again with its full time after a restart of the service or a reboot.

#### Scenario: Nobody joins
- **WHEN** the operator asks for the rover's own network and no device reaches the rover through it within 180 s
- **THEN** the rover SHALL return to the mode before, and the last result SHALL be `reverted`

#### Scenario: Home Wi-Fi out of range
- **WHEN** the operator asks for `home` on the rover's own network and no known network connects within 90 s
- **THEN** the rover's own network SHALL be back on

### Requirement: Wi-Fi requests that are refused
The network service SHALL refuse a request while the vehicle is armed or was armed when last heard, and a request to leave the rover's own network while the vehicle state is missing or older than 5 s. It SHALL not carry out a request without a valid mode or time, or one more than 60 s old.

#### Scenario: Armed
- **WHEN** a request arrives while the vehicle is armed
- **THEN** the Wi-Fi SHALL stay as it is, and the last result SHALL be `refused`

### Requirement: Network state and the Wi-Fi watchdog
The network service SHALL write its state to `/dev/shm/rover_units/network.state` at least every 2 s: mode, what is active (`home`, `rover`, `switching`, `none`), network name, address, joined devices, a text for the operator, when a switch is taken back, the last request and its result, and the name of the rover's own network. It SHALL remove the file when it stops, and leave the network as it is. While a state not older than 15 s says `rover` or `switching`, the Wi-Fi watchdog SHALL do nothing.

#### Scenario: Watchdog stands down
- **WHEN** the rover's own network is up
- **THEN** the Wi-Fi watchdog SHALL NOT reconnect the card, restart NetworkManager or reload the driver

### Requirement: Installing the rover's own network
`scripts/install_rover_network.sh` SHALL set up the access point profile, the settings, the mode and the unit without switching any network itself. The password SHALL be stored only in the NetworkManager profile and SHALL never be printed. A switch to `rover` or `home` given to the installer SHALL be watched and taken back like a request from the page.

#### Scenario: Install while on a known network
- **WHEN** the installer runs in the default mode while the rover is connected to a known network
- **THEN** the rover SHALL stay connected to it

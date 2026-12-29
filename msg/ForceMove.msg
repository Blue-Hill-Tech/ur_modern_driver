# Non-latched, per-turn request/reply protocol. Profiles live on the driver.
uint8 PREPARE=1
uint8 CONSENT=2
uint8 CANCEL=3
uint8 AVAILABLE=4
uint8 READY=5
uint8 ACTIVE=6
uint8 VERIFYING=7
uint8 SUCCESS=8
uint8 FAILED=9
uint8 state
int32 robot_id
int64 action_id
string profile
float64 torque
float64 timeout
# Flange to basket [m, rotation vector] and fixed [kg, flange CoG metres].
float64[6] tcp_offset
float64[4] payload
bool release
string session
uint64 challenge
string reason

# One perceived object; mirrors the internal ObjectEstimate dataclass.
uint8 CUBE=0
uint8 DRAWER=1
uint8 TABLE=2

string id
string label
geometry_msgs/PoseStamped pose
geometry_msgs/Vector3 size
uint8 kind
float64 confidence
bool visible
bool dirty

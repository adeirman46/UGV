# The VLM's reading of one camera frame: the slow semantic loop's output.
#
# Published by ugv_semantics/vlm_node, consumed by ugv_semantics/
# risk_segmentation_node, which turns each region's label into a SAM 3 prompt
# and paints its risk into a per-pixel risk image.

# stamp = the camera frame the VLM looked at, NOT when the answer arrived. A
# 3-second answer describes a scene 3 seconds old, and a consumer can only tell
# that if the stamp says so.
std_msgs/Header header

string scene                # one line, e.g. "forest trail, wet"
string notes                # one line of advice, e.g. "stay on the trail"
TerrainRegion[] regions

string model                # which VLM answered
float32 latency_s           # request to answer, seconds

# True when this is the last good answer re-published because the current one
# is late or did not parse. Consumers keep using it, but the vehicle slows down.
bool stale

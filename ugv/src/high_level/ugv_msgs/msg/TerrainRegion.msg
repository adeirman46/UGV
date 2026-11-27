# One kind of surface or object the VLM sees in a frame, and what it thinks of
# driving on or into it.
#
# `label` does two jobs: it is what a person reads, and it is the text prompt
# SAM 3 segments. So it is a short concrete noun phrase ("mud puddle",
# "fallen log"), never a sentence — SAM 3 finds noun phrases, not instructions.

string label

# 0 = drive on it without a second thought, 1 = never. The semantic layer of the
# terrain map takes this value directly, and it can only ADD cost to what the
# LiDAR already says: a 0.0 here never clears a LiDAR obstacle.
float32 risk

# A surface to stay on when there is a choice (the trail, the gravel road).
bool preferred

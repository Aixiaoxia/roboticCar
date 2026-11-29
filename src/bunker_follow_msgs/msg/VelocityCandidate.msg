# Tracking commands carry the original image timestamp.
std_msgs/Header header
geometry_msgs/Twist twist

# False commands an immediate stop regardless of the velocity fields.
bool tracking_valid

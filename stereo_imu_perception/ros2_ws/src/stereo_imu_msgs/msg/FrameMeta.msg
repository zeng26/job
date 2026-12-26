# Provenance metadata paired 1-to-1 with sensor_msgs/Image by exact (header.stamp, header.frame_id).
# Keeps sensor_msgs/Image header.frame_id strictly compliant with REP-103 optical frame names
# while preserving original capture identity inside standard rosbags.
std_msgs/Header header

string source
uint32 generation
uint32 sequence
int64 trigger_id
string clock_id
string stamp_kind
uint64 driver_ns
uint64 dq_ns
int64 ros_epoch_offset_ns
uint32 bytes_used
bool marker_ok
string drop_reason
string image_source_kind

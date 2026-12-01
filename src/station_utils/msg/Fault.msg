# Fault state of a node (e.g. published latched on /fault by movement_controller).
bool    fault        # true => a fault is active
string  message      # human-readable fault description; empty if fault == false
string  source_node  # fully-qualified name of the faulty node; empty if fault == false

#!/usr/bin/env python3
"""Same graph rqt_graph draws (its own Graph + dotcode generator, 'Nodes/Topics (active)', debug hidden), saved as .dot."""
import sys, time, rclpy
from rqt_graph.rosgraph2_impl import Graph
from rqt_graph.dotcode import RosGraphDotcodeGenerator, NODE_TOPIC_GRAPH
from qt_dotgraph.pydotfactory import PydotFactory
rclpy.init(); node = rclpy.create_node('rqt_graph_export')
end = time.time() + 4
while time.time() < end: rclpy.spin_once(node, timeout_sec=0.2)
g = Graph(node); g.set_node_stale(5.0); g.update()
dot = RosGraphDotcodeGenerator(node).generate_dotcode(rosgraphinst=g, ns_filter='-/rqt_graph_export', topic_filter='/',
      graph_mode=NODE_TOPIC_GRAPH, dotcode_factory=PydotFactory(), quiet=True, hide_dead_end_topics=False,
      hide_single_connection_topics=False, group_tf_nodes=True, hide_dynamic_reconfigure=True, orientation='LR')
open(sys.argv[1], 'w').write(dot); print('nodes:', sorted(g.nn_nodes))

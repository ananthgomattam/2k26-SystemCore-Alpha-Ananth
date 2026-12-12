package first.robot.v2_Redundancy.superstructure;

import first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureEdges.Edge;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Queue;

public class V2_RedundancySuperstructureGraph {

  private static final Map<V2_RedundancySuperstructureState, List<Edge>> OUTGOING = new HashMap<>();

  static {
    for (Edge edge : V2_RedundancySuperstructureEdges.EDGES) {
      List<Edge> list = OUTGOING.get(edge.from());
      if (list == null) {
        list = new ArrayList<>();
        OUTGOING.put(edge.from(), list);
      }
      list.add(edge);
    }
  }

  public static boolean isAllowed(Edge edge, boolean hasAlgae) {
    return switch (edge.algaeRequirement()) {
      case ANY -> true;
      case WITH_ALGAE -> hasAlgae;
      case WITHOUT_ALGAE -> !hasAlgae;
    };
  }

  public static Optional<V2_RedundancySuperstructureState> nextStep(
      V2_RedundancySuperstructureState current,
      V2_RedundancySuperstructureState goal,
      boolean hasAlgae) {
    if (current == goal) {
      return Optional.empty();
    }

    Map<V2_RedundancySuperstructureState, V2_RedundancySuperstructureState> cameFrom =
        new HashMap<>(); // key came from value
    Queue<V2_RedundancySuperstructureState> queue = new ArrayDeque<>();

    cameFrom.put(current, null);
    queue.add(current);

    while (!queue.isEmpty()) {
      V2_RedundancySuperstructureState state = queue.poll();
      if (state == goal) {
        break;
      }
      for (Edge e : OUTGOING.getOrDefault(state, List.of())) {
        if (isAllowed(e, hasAlgae) && !cameFrom.containsKey(e.to())) {
          cameFrom.put(e.to(), state);
          queue.add(e.to());
        }
      }
    }

    if (!cameFrom.containsKey(goal)) {
      return Optional.empty();
    }

    V2_RedundancySuperstructureState next = goal;
    while (cameFrom.get(next) != current) {
      next = cameFrom.get(next);
    }

    return Optional.of(next);
  }
}

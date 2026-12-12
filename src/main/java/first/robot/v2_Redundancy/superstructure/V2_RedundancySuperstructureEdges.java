package first.robot.v2_Redundancy.superstructure;

import static first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureEdges.AlgaeRequirement.ANY;
import static first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureEdges.AlgaeRequirement.WITHOUT_ALGAE;
import static first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureEdges.AlgaeRequirement.WITH_ALGAE;
import static first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureState.*;

import java.util.List;

public class V2_RedundancySuperstructureEdges {
  public enum AlgaeRequirement {
    ANY,
    WITHOUT_ALGAE,
    WITH_ALGAE
  }

  public record Edge(
      V2_RedundancySuperstructureState from,
      V2_RedundancySuperstructureState to,
      AlgaeRequirement algaeRequirement) {
    @Override
    public String toString() {
      return from + " -> " + to;
    }
  }

  public static final List<Edge> EDGES =
      List.of(
          // START
          new Edge(START, STOW_DOWN, ANY),
          // STOW_DOWN
          new Edge(STOW_DOWN, L1, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, L2, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, L3, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, L4, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, INTAKE_STATION, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, FLOOR_ACQUISITION, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, REEF_ACQUISITION_L2, ANY),
          new Edge(STOW_DOWN, REEF_ACQUISITION_L3, ANY),
          new Edge(STOW_DOWN, INTERMEDIATE_WAIT_FOR_ELEVATOR, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, FUNNEL_CLOSE_WITH_STOW_DOWN, WITHOUT_ALGAE),
          new Edge(STOW_DOWN, CLIMB, WITHOUT_ALGAE),
          // STOW_UP
          new Edge(STOW_UP, REEF_ACQUISITION_L2, ANY),
          new Edge(STOW_UP, REEF_ACQUISITION_L3, ANY),
          new Edge(STOW_UP, BARGE, WITH_ALGAE),
          new Edge(STOW_UP, PROCESSOR, WITH_ALGAE),
          new Edge(STOW_UP, INTERMEDIATE_WAIT_FOR_ARM, WITH_ALGAE),
          new Edge(STOW_UP, FUNNEL_CLOSE_WITH_STOW_UP, WITH_ALGAE),
          // L1
          new Edge(L1, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(L1, L2, ANY),
          new Edge(L1, L3, ANY),
          new Edge(L1, L4, ANY),
          new Edge(L1, SCORE_L1, WITHOUT_ALGAE),
          new Edge(L1, FLOOR_ACQUISITION, ANY),
          new Edge(L1, INTERMEDIATE_WAIT_FOR_ELEVATOR, ANY),
          // L2
          new Edge(L2, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(L2, L1, ANY),
          new Edge(L2, L3, ANY),
          new Edge(L2, L4, ANY),
          new Edge(L2, SCORE_L2, WITHOUT_ALGAE),
          new Edge(L2, FLOOR_ACQUISITION, ANY),
          new Edge(L2, INTERMEDIATE_WAIT_FOR_ELEVATOR, ANY),
          // L3
          new Edge(L3, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(L3, L1, ANY),
          new Edge(L3, L2, ANY),
          new Edge(L3, L4, ANY),
          new Edge(L3, SCORE_L3, WITHOUT_ALGAE),
          new Edge(L3, REEF_ACQUISITION_L2, ANY),
          new Edge(L3, REEF_ACQUISITION_L3, ANY),
          new Edge(L3, INTERMEDIATE_WAIT_FOR_ARM, ANY),
          // L4
          new Edge(L4, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(L4, L1, ANY),
          new Edge(L4, L2, ANY),
          new Edge(L4, L3, ANY),
          new Edge(L4, L4_PLUS, ANY),
          new Edge(L4, SCORE_L4, WITHOUT_ALGAE),
          new Edge(L4, REEF_ACQUISITION_L2, ANY),
          new Edge(L4, REEF_ACQUISITION_L3, ANY),
          new Edge(L4, INTERMEDIATE_WAIT_FOR_ARM, ANY),
          // L4_PLUS
          new Edge(L4_PLUS, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(L4_PLUS, L4, ANY),
          new Edge(L4_PLUS, SCORE_L4_PLUS, WITHOUT_ALGAE),
          // INTAKE_STATION
          new Edge(INTAKE_STATION, STOW_DOWN, WITHOUT_ALGAE),
          // SCORE_L1
          new Edge(SCORE_L1, L1, WITHOUT_ALGAE),
          // SCORE_L2
          new Edge(SCORE_L2, L2, WITHOUT_ALGAE),
          // SCORE_L3
          new Edge(SCORE_L3, L3, WITHOUT_ALGAE),
          // SCORE_L4
          new Edge(SCORE_L4, L4, WITHOUT_ALGAE),
          // SCORE_L4_PLUS
          new Edge(SCORE_L4_PLUS, L4_PLUS, WITHOUT_ALGAE),
          // FLOOR_ACQUISITION
          new Edge(FLOOR_ACQUISITION, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(FLOOR_ACQUISITION, INTAKE_FLOOR, WITHOUT_ALGAE),
          new Edge(FLOOR_ACQUISITION, INTERMEDIATE_WAIT_FOR_ELEVATOR, ANY),
          // INTAKE_FLOOR
          new Edge(INTAKE_FLOOR, FLOOR_ACQUISITION, ANY),
          // REEF_ACQUISITION_L2
          new Edge(REEF_ACQUISITION_L2, STOW_UP, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L2, REEF_ACQUISITION_L3, ANY),
          new Edge(REEF_ACQUISITION_L2, INTAKE_REEF_L2, WITHOUT_ALGAE),
          new Edge(REEF_ACQUISITION_L2, DROP_REEF_L2, WITHOUT_ALGAE),
          new Edge(REEF_ACQUISITION_L2, BARGE, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L2, PROCESSOR, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L2, INTERMEDIATE_WAIT_FOR_ARM, ANY),
          // REEF_ACQUISITION_L3
          new Edge(REEF_ACQUISITION_L3, STOW_UP, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L3, REEF_ACQUISITION_L2, ANY),
          new Edge(REEF_ACQUISITION_L3, INTAKE_REEF_L3, WITHOUT_ALGAE),
          new Edge(REEF_ACQUISITION_L3, DROP_REEF_L3, WITHOUT_ALGAE),
          new Edge(REEF_ACQUISITION_L3, BARGE, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L3, PROCESSOR, WITH_ALGAE),
          new Edge(REEF_ACQUISITION_L3, INTERMEDIATE_WAIT_FOR_ARM, ANY),
          // INTAKE_REEF_L2
          new Edge(INTAKE_REEF_L2, REEF_ACQUISITION_L2, ANY),
          new Edge(INTAKE_REEF_L2, DROP_REEF_L2, WITH_ALGAE),
          // INTAKE_REEF_L3
          new Edge(INTAKE_REEF_L3, REEF_ACQUISITION_L3, ANY),
          new Edge(INTAKE_REEF_L3, DROP_REEF_L3, WITH_ALGAE),
          // DROP_REEF_L2
          new Edge(DROP_REEF_L2, REEF_ACQUISITION_L2, ANY),
          // DROP_REEF_L3
          new Edge(DROP_REEF_L3, REEF_ACQUISITION_L3, ANY),
          // BARGE
          new Edge(BARGE, STOW_UP, WITH_ALGAE),
          new Edge(BARGE, REEF_ACQUISITION_L2, ANY),
          new Edge(BARGE, REEF_ACQUISITION_L3, ANY),
          new Edge(BARGE, SCORE_BARGE, WITH_ALGAE),
          new Edge(BARGE, PROCESSOR, WITH_ALGAE),
          new Edge(BARGE, INTERMEDIATE_WAIT_FOR_ARM, WITHOUT_ALGAE),
          // SCORE_BARGE
          new Edge(SCORE_BARGE, BARGE, ANY),
          // PROCESSOR
          new Edge(PROCESSOR, STOW_UP, WITH_ALGAE),
          new Edge(PROCESSOR, REEF_ACQUISITION_L2, ANY),
          new Edge(PROCESSOR, REEF_ACQUISITION_L3, ANY),
          new Edge(PROCESSOR, BARGE, WITH_ALGAE),
          new Edge(PROCESSOR, SCORE_PROCESSOR, WITH_ALGAE),
          new Edge(PROCESSOR, INTERMEDIATE_WAIT_FOR_ARM, WITHOUT_ALGAE),
          // SCORE_PROCESSOR
          new Edge(SCORE_PROCESSOR, PROCESSOR, ANY),
          // INTERMEDIATE_WAIT_FOR_ELEVATOR
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, STOW_UP, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, REEF_ACQUISITION_L2, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, REEF_ACQUISITION_L3, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, BARGE, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, PROCESSOR, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ELEVATOR, INTERMEDIATE_WAIT_FOR_ARM, WITHOUT_ALGAE),
          // INTERMEDIATE_WAIT_FOR_ARM
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, STOW_DOWN, WITHOUT_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, STOW_UP, WITH_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, L1, WITHOUT_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, L2, WITHOUT_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, L4_PLUS, ANY),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, FLOOR_ACQUISITION, WITHOUT_ALGAE),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, REEF_ACQUISITION_L2, ANY),
          new Edge(INTERMEDIATE_WAIT_FOR_ARM, REEF_ACQUISITION_L3, ANY),
          // FUNNEL_CLOSE_WITH_STOW_UP
          new Edge(FUNNEL_CLOSE_WITH_STOW_UP, STOW_UP, WITH_ALGAE),
          // FUNNEL_CLOSE_WITH_STOW_DOWN
          new Edge(FUNNEL_CLOSE_WITH_STOW_DOWN, STOW_DOWN, WITHOUT_ALGAE),
          // CLIMB
          new Edge(CLIMB, STOW_DOWN, WITHOUT_ALGAE));
}

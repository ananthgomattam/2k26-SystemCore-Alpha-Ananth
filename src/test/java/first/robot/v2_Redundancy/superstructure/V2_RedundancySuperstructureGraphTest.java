package first.robot.v2_Redundancy.superstructure;

import static first.robot.v2_Redundancy.superstructure.V2_RedundancySuperstructureState.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;
import org.junit.jupiter.api.Test;

class V2_RedundancySuperstructureGraphTest {

  @Test
  void startToScoreL4GoesThroughStowDown() {
    assertEquals(
        Optional.of(STOW_DOWN), V2_RedundancySuperstructureGraph.nextStep(START, SCORE_L4, false));
  }

  @Test
  void bargeIsUnreachableWithoutAlgae() {
    assertEquals(
        Optional.empty(), V2_RedundancySuperstructureGraph.nextStep(STOW_DOWN, BARGE, false));
  }

  @Test
  void bargeWithAlgaeGoesThroughReefAcquisition() {
    assertEquals(
        Optional.of(REEF_ACQUISITION_L2),
        V2_RedundancySuperstructureGraph.nextStep(STOW_DOWN, BARGE, true));
  }

  @Test
  void alreadyAtGoalHasNoNextStep() {
    assertEquals(Optional.empty(), V2_RedundancySuperstructureGraph.nextStep(L4, L4, false));
  }

  @Test
  void bargeToStowDownWithoutAlgaeGoesThroughIntermediate() {
    assertEquals(
        Optional.of(INTERMEDIATE_WAIT_FOR_ARM),
        V2_RedundancySuperstructureGraph.nextStep(BARGE, STOW_DOWN, false));
  }

  @Test
  void everyCoralScoreIsReachableFromStartWithoutAlgae() {
    for (V2_RedundancySuperstructureState goal :
        new V2_RedundancySuperstructureState[] {
          SCORE_L1, SCORE_L2, SCORE_L3, SCORE_L4, SCORE_L4_PLUS, INTAKE_STATION, CLIMB
        }) {
      assertTrue(
          V2_RedundancySuperstructureGraph.nextStep(START, goal, false).isPresent(),
          "no path from START to " + goal);
    }
  }

  @Test
  void everyAlgaeScoreIsReachableFromStowUpWithAlgae() {
    for (V2_RedundancySuperstructureState goal :
        new V2_RedundancySuperstructureState[] {SCORE_BARGE, SCORE_PROCESSOR}) {
      assertTrue(
          V2_RedundancySuperstructureGraph.nextStep(STOW_UP, goal, true).isPresent(),
          "no path from STOW_UP to " + goal);
    }
  }
}

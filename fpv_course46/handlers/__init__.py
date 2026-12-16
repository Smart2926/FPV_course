from ..flight_state import FlightState
from .handler import FlightStateHandler
from .waiting_for_system import WaitingForSystemHandler
from .prearm_check import PrearmCheckHandler
from .setting_guided import SettingGuidedHandler
from .arming import ArmingHandler
from .taking_off import TakingOffHandler
from .hovering import HoveringHandler
from .movement_test import MovementTestHandler
from .landing import LandingHandler
from .waiting_for_landing import WaitingForLandingHandler


HANDLERS: dict[FlightState, FlightStateHandler] = {
    FlightState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
    FlightState.PREARM_CHECK: PrearmCheckHandler(),
    FlightState.SETTING_GUIDED: SettingGuidedHandler(),
    FlightState.ARMING: ArmingHandler(),
    FlightState.TAKING_OFF: TakingOffHandler(),
    FlightState.HOVERING: HoveringHandler(),
    FlightState.MOVEMENT_TEST: MovementTestHandler(),
    FlightState.LANDING: LandingHandler(),
    FlightState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
}

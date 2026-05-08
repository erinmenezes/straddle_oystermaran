from enum import Enum

class State(Enum):
    
    IDLE = "IDLE"
    PRE_ALIGN = "PRE-ALIGN"
    APPROACHING = "APPROACHING"
    CENTERING = "CENTERING"
    FLIPPING = "FLIPPING"
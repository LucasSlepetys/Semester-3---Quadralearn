/*
 * Normal PC/Pi UART timing. These settings are returned by system/get_info.
 * Python reads the heartbeat interval instead of owning another robot default.
 * Link loss holds supported preparation; it never disables PWM automatically.
 */
#include "communication_settings.h"
const CommunicationSettings ROBOT_COMMUNICATION_SETTINGS = {
    115200,  // UART baud rate; also selected by the PC/Pi when opening the port.
    250000,  // Controller heartbeat interval [us].
    1500000, // No valid heartbeat for this long means control-link loss [us].

    // changed from 200000 to 1000000 during testing
    1000000 // Automatic locomotion status period [us]; replies have priority.
};

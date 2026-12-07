/*
 * hermes_ble.h
 *
 *  Created on: Apr 6, 2025
 *      Author: atom2
 */

#ifndef APP_HERMES_BLE_H_
#define APP_HERMES_BLE_H_




#define COPY_UUID_128(uuid_struct, uuid_15, uuid_14, uuid_13, uuid_12, uuid_11, uuid_10, uuid_9, uuid_8, uuid_7, uuid_6, uuid_5, uuid_4, uuid_3, uuid_2, uuid_1, uuid_0) \
do {\
    uuid_struct[0] = uuid_0; uuid_struct[1] = uuid_1; uuid_struct[2] = uuid_2; uuid_struct[3] = uuid_3; \
        uuid_struct[4] = uuid_4; uuid_struct[5] = uuid_5; uuid_struct[6] = uuid_6; uuid_struct[7] = uuid_7; \
            uuid_struct[8] = uuid_8; uuid_struct[9] = uuid_9; uuid_struct[10] = uuid_10; uuid_struct[11] = uuid_11; \
                uuid_struct[12] = uuid_12; uuid_struct[13] = uuid_13; uuid_struct[14] = uuid_14; uuid_struct[15] = uuid_15; \
}while(0)



// EEG Service: 9fa480e0-4967-11e5-a151-0002a5d5c51b
#define COPY_EEG_SERVICE_UUID(uuid_struct)      COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x80, 0xe0, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)
#define COPY_EEG_DATA_UUID(uuid_struct)         COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x80, 0xe1, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)
#define COPY_EEG_CONFIG_UUID(uuid_struct)       COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x80, 0xe2, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)


#define COPY_EVENT_SERVICE_UUID(uuid_struct) 	COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x83, 0x00, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)
#define COPY_EVENT_UUID(uuid_struct) 			COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x83, 0x01, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)


#define COPY_MOTION_SERVICE_UUID(uuid_struct) COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x82, 0x00, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)
#define COPY_MOTION_UUID(uuid_struct) COPY_UUID_128(uuid_struct, 0x9f, 0xa4, 0x82, 0x01, 0x49, 0x67, 0x11, 0xe5, 0xa1, 0x51, 0x00, 0x02, 0xa5, 0xd5, 0xc5, 0x1b)

/*
 * Motion packet (characteristic 9fa48201, notify, 50 Hz while connected):
 * 9 x int16, little-endian, in this order:
 *   [0..2] accel X, Y, Z  (ISM330, +/-2 g,      0.061 mg/LSB)
 *   [3..5] gyro  X, Y, Z  (ISM330, +/-250 dps,  8.75 mdps/LSB)
 *   [6..8] mag   X, Y, Z  (LIS3MDL, +/-4 gauss, 6842 LSB/gauss)
 * All axes travel in this one packet: separate gyro / compass characteristics were tried and dropped.
 * Decoders: viziaMobile2 MotionDataParser.kt, NucleusKit hermes/realtime/proxy.py.
 */
#define MOTION_PACKET_LENGTH            18



#define NEW_NOTIFY_CHAR_VALUE_LENGTH    241


#endif /* APP_HERMES_BLE_H_ */

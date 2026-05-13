#include "Efex.h"
#include "handleRS485.h"


MeterConfig_t efexConfig;

WTMefex_t Efex_register_details[MAX_EFEX_REGISTERS] = {
  {"Cumulative Flow", 0x802, FLOAT_TYPE},
  {"Cumulative Flow", 0x803, FLOAT_TYPE},
  {"Instantaneous Flow", 0x805, FLOAT_TYPE}
};

void readWTMEFEX() {
    uint8_t efex_slaveid;
    int i;
    uint16_t j;

    // Iterate through each slave to read data
    for (i = 0; i < MAX_SLAVES; i++) {
        efex_slaveid = efexConfig.slaveID[i];  // Get slave ID from configuration

        // Only proceed if the slave ID is valid
        if (efex_slaveid != 0) {

            // Initialize pointers to store values in the appropriate register structure
            wtm_efex_value = &wtm_max_slaves_array[i].wtm_efex_reg_val[0];

            // Ensure the pointer is valid
            if (wtm_efex_value == nullptr) {
                logMessage(ERROR, "EFEX value null");
                return;
            }

            // Initialize Modbus communication for the given slave ID
            initializeModbus(efex_slaveid);

            logMessage(INFO, "EFEX Water Meter Readings for Slave ID %u", efex_slaveid);

            // Read the Cumulative Flow (MSB + LSB) and Instantaneous Flow registers
            // Read Cumulative Flow (0x802 for MSB, 0x803 for LSB)
            uint32_t cumulativeFlow = readModbus("Cumulative Flow", 0x802, efex_slaveid, 4, FLOAT_TYPE, EFEX, efex_slaveid);

            mst_nb_delay(50);

            // Read Instantaneous Flow (0x805)
            float instantaneousFlow = readModbus("Instantaneous Flow", 0x805, efex_slaveid, 2, FLOAT_TYPE, EFEX, efex_slaveid);


            wtm_efex_value[0] = cumulativeFlow;      // Cumulative Flow
            wtm_efex_value[1] = instantaneousFlow;   // Instantaneous Flow

        }
    }
}
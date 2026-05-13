#include "DN50.h"
#include "handleRS485.h"

MeterConfig_t labtechdn50Config;

WTMltechdn50_t Labtechdn50_register_details[MAX_LTECH_REGISTERS] = 
{
  {"Instant Flow", 1447, BIG_ENDIAN_TYPE_DN50},
  {"Total Flow", 1453, BIG_ENDIAN_TYPE_DN50}
};

void readWTMLTECHDN50() {
    uint8_t ltech50_slaveid;
    uint16_t j;

    for(int i = 0; i < MAX_SLAVES; i++) {
        ltech50_slaveid = labtechdn50Config.slaveID[i];

        if (ltech50_slaveid != 0) {
            wtm_ltechdn50_value = &wtm_max_slaves_array[i].wtm_ltechdn50_reg_val[0];

            if (wtm_ltechdn50_value == nullptr) {
                logMessage(ERROR, "WTM value null");
                return;
            }

            initializeModbus(ltech50_slaveid);

            logMessage(INFO, "Labtech DN50 Water Meter Readings for Slave ID %u", ltech50_slaveid);

            for (j = 0; j < MAX_LTECHDN50_REGISTERS; j++) {
                wtm_ltechdn50_value[j] = readModbus(
                    Labtechdn50_register_details[j].name,
                    Labtechdn50_register_details[j].address - 1,
                    i,
                    2,
                    Labtechdn50_register_details[j].type,
                    LABTECHDN50,
                    ltech50_slaveid
                );
                mst_nb_delay(100);
            }
        }
    }
}

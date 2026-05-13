#include "Labtech.h"
#include "handleRS485.h"


MeterConfig_t labtechConfig;

WTMltech_t Labtech_register_details[MAX_LTECH_REGISTERS] = 
{
  {"Total Flow",0, BIG_ENDIAN_TYPE},
  {"Instant Flow",2, BIG_ENDIAN_TYPE}
};

void readWTMLTECH()
{
    uint8_t ltech_slaveid;
    int i;
    uint16_t j;

    for(int i = 0; i < MAX_SLAVES; i++)
    {
        ltech_slaveid = labtechConfig.slaveID[i];

        if(ltech_slaveid != 0)
        {   

            wtm_ltech_value = &wtm_max_slaves_array[i].wtm_ltech_reg_val[0];

            if(wtm_ltech_value == nullptr)
            {
               logMessage(ERROR,"WTM value null");
               return;
            }

            initializeModbus(ltech_slaveid);

            logMessage(INFO,"Labtech Water Meter Readings for Slave ID %u",ltech_slaveid);

            for(j = 0 ; j < MAX_LTECH_REGISTERS; j++)
            {     
                  wtm_ltech_value[j] = readModbus(Labtech_register_details[j].name,0, i, 4, Labtech_register_details[j].type, LABTECH, ltech_slaveid);
                  mst_nb_delay(50);
            }
        }
    }
}
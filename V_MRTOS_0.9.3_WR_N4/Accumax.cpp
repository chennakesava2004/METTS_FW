#include "Accumax.h"
#include "handleRS485.h"

MeterConfig_t accumaxConfig;

WTMamax_t Accumax_register_details[MAX_AMAX_REGISTERS] = 
{
  {"Current Flow",0,FLOAT_INV},
  {"Totalizer 1",0,FLOAT_INV},
  {"Totalizer 2",0,FLOAT_INV}
};

void readWTMAMAX()
{
    uint8_t amax_slaveid;
    int i;
    uint16_t j;

    for(int i = 0; i < MAX_SLAVES; i++)
    {
        amax_slaveid = accumaxConfig.slaveID[i];

        if(amax_slaveid != 0)
        {   

            wtm_amax_value = &wtm_max_slaves_array[i].wtm_amax_reg_val[0];

            if(wtm_amax_value == nullptr)
            {
               logMessage(ERROR,"WTM value null");
               return;
            }

            initializeModbus(amax_slaveid);

            logMessage(INFO,"Accumax Water Meter Readings for Slave ID %u",amax_slaveid);

            for(j = 0 ;j < MAX_AMAX_REGISTERS; j++)
            {     
                   wtm_amax_value[j] = readModbus(Accumax_register_details[j].name, Accumax_register_details[j].address, i, 6, Accumax_register_details[j].type, ACCUMAX, amax_slaveid);
                   mst_nb_delay(50);
            }
            uint32_t final_tot = (65535 * wtm_amax_value[2]) + wtm_amax_value[1];
            logMessage(INFO,"Final Totalizer(%u): %0.2f",amax_slaveid,(float)(final_tot));
        }
    }
}
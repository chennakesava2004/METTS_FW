#include "Sunstar.h"
#include "handleRS485.h"

MeterConfig_t sunstarConfig;

Sunstar_t Sunstar_register_details[MAX_SUNSTAR_REGISTERS] = 
{
    // {"Active Power", 190, "V1", 1000, INT},
    // {"KW Load-R", 175, "V2", 1000, INT},
    // {"KW Load-Y", 176, "V3", 1000, INT},
    // {"KW Load-B", 177, "V4", 1000, INT},
    // {"Reactive Power", 192, "V5", 1000, INT},
    // {"KVAR Load-R", 181, "V6", 1000, INT},
    // {"KVAR Load-Y", 182, "V7", 1000, INT},
    // {"KVAR Load-B", 183, "V8", 1000, INT},
    // {"Power Factor", 174, "V9", 100, INT},
    // {"Apparent Power", 191, "V13", 1000, INT},
    // {"KVA Load-R", 178, "V14", 1000, INT},
    // {"KVA Load-Y", 179, "V15", 1000, INT},
    // {"KVA Load-B", 180, "V16", 1000, INT},
    // {"Voltage-R", 168, "V22", 10, INT},
    // {"Voltage-Y", 169, "V23", 10, INT},
    // {"Voltage-B", 170, "V24", 10, INT},
    // {"Current-R", 171, "V26", 1000, INT},
    // {"Current-Y", 172, "V27", 1000, INT},
    // {"Current-B", 173, "V28", 1000, INT},
    // {"Frequency", 167, "V29", 10, INT},
    {"Power Consumption", 151, "V30", 1000, INT},
    {"Export Active", 152, "V31", 1000, INT},
    // {"Import Reactive", 186, "V32", 1000, INT},
    // {"Import Apparent", 184, "V34", 1000, INT},
    // {"Export Apparent", 185, "V35", 1000, INT},
    {"Maintance Charge", 163, "V36", 1000, INT},
    {"Balance Amount", 162, "V37", 100, INT}
    // {"EB R Phase LOAD SETTING", 193, 100},
    // {"EB Y Phase LOAD SETTING", 194, 100},
    // {"EB B Phase LOAD SETTING", 195, 100},
    // {"DG R Phase LOAD SETTING", 196, 100},
    // {"DG Y Phase LOAD SETTING", 197, 100},
    // {"DG B Phase LOAD SETTING", 198, 100}
};

void readSunstar()
{
    uint8_t sun_slaveid;
    int i;
    uint16_t j;

    for(int i = 0; i < MAX_SLAVES; i++)
    {
        sun_slaveid = sunstarConfig.slaveID[i];

        if(sun_slaveid != 0)
        {   

            elm_value = &elm_max_slaves_array[i].elm_reg_val[0];

            if(elm_value == nullptr)
            {
               logMessage(ERROR,"ELM value null");
               return;
            }

            initializeModbus(sun_slaveid);

            // logMessage(INFO,"Sunstar Electric Meter readings for Slave ID %u",sun_slaveid);

            for(j = 0 ;j < MAX_SUNSTAR_REGISTERS; j++)
            {  
                elm_value[j] = elm_value[j] = (readModbus(Sunstar_register_details[j].name,
                          Sunstar_register_details[j].address,
                          i,
                          2,
                          Sunstar_register_details[j].type,
                          SUNSTAR,
                          sun_slaveid) * 40)
               / Sunstar_register_details[j].scaling_factor;
                    mst_nb_delay(50);
            }
          // vTaskDelay((delayRS485 * 60 * 1000) / portTICK_RATE_MS); 
        }
    }
}

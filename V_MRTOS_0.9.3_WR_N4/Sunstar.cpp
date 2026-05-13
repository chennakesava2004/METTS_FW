// #include "Sunstar.h"
// #include "handleRS485.h"

// MeterConfig_t sunstarConfig;

// Sunstar_t Sunstar_register_details[MAX_SUNSTAR_REGISTERS] = 
// {
//     // {"Active Power", 190, "V1", 1000, INT},
//     // {"KW Load-R", 175, "V2", 1000, INT},
//     // {"KW Load-Y", 176, "V3", 1000, INT},
//     // {"KW Load-B", 177, "V4", 1000, INT},
//     // {"Reactive Power", 192, "V5", 1000, INT},
//     // {"KVAR Load-R", 181, "V6", 1000, INT},
//     // {"KVAR Load-Y", 182, "V7", 1000, INT},
//     // {"KVAR Load-B", 183, "V8", 1000, INT},
//     // {"Power Factor", 174, "V9", 100, INT},
//     // {"Apparent Power", 191, "V13", 1000, INT},
//     // {"KVA Load-R", 178, "V14", 1000, INT},
//     // {"KVA Load-Y", 179, "V15", 1000, INT},
//     // {"KVA Load-B", 180, "V16", 1000, INT},
//     // {"Voltage-R", 168, "V22", 10, INT},
//     // {"Voltage-Y", 169, "V23", 10, INT},
//     // {"Voltage-B", 170, "V24", 10, INT},
//     // {"Current-R", 171, "V26", 1000, INT},
//     // {"Current-Y", 172, "V27", 1000, INT},
//     // {"Current-B", 173, "V28", 1000, INT},
//     // {"Frequency", 167, "V29", 10, INT},
//     {"Power Consumption", 151, "V30", 1000, INT},
//     {"Export Active", 152, "V31", 1000, INT},
//     // {"Import Reactive", 186, "V32", 1000, INT},
//     // {"Import Apparent", 184, "V34", 1000, INT},
//     // {"Export Apparent", 185, "V35", 1000, INT},
//     {"Maintance Charge", 163, "V36", 1000, INT},
//     {"Balance Amount", 162, "V37", 100, INT}
//     // {"EB R Phase LOAD SETTING", 193, 100},
//     // {"EB Y Phase LOAD SETTING", 194, 100},
//     // {"EB B Phase LOAD SETTING", 195, 100},
//     // {"DG R Phase LOAD SETTING", 196, 100},
//     // {"DG Y Phase LOAD SETTING", 197, 100},
//     // {"DG B Phase LOAD SETTING", 198, 100}
// };

// void readSunstar()
// {
//     uint8_t sun_slaveid;
//     int i;
//     uint16_t j;

//     for(int i = 0; i < MAX_SLAVES; i++)
//     {
//         sun_slaveid = sunstarConfig.slaveID[i];


//         if(sun_slaveid != 0)
//         {   

//             elm_value = &elm_max_slaves_array[i].elm_reg_val[0];

//             if(elm_value == nullptr)
//             {
//                logMessage(ERROR,"ELM value null");
//                return;
//             }

//             initializeModbus(sun_slaveid);

//             // logMessage(INFO,"Sunstar Electric Meter readings for Slave ID %u",sun_slaveid);

//             for(j = 0 ;j < MAX_SUNSTAR_REGISTERS; j++)
//             {  
//                 elm_value[j] = readModbus(Sunstar_register_details[j].name, Sunstar_register_details[j].address, i, 2, Sunstar_register_details[j].type, SUNSTAR, sun_slaveid) / (Sunstar_register_details[j].scaling_factor);
//                     mst_nb_delay(50);
//             }
//           // vTaskDelay((delayRS485 * 60 * 1000) / portTICK_RATE_MS); 
//         }
//     }
// }


// // ##########################
// //      SIMULATED DATA 
// // ###########################

// #include "Sunstar.h"
// #include "handleRS485.h"

// /* -------------------------------------------------
//  * SIMULATION CONFIG
//  * ------------------------------------------------- */

// // Update interval: 1.5 hours (90 minutes)
// static const unsigned long UPDATE_INTERVAL_MS =60UL * 1000UL;

// // Simulation state
// static unsigned long last_update_time = 0;

// static float simulated_power_consumption = 0.3f;
// static float simulated_dg_consumption    = 0.8f;

// /* -------------------------------------------------
//  * RANDOM INCREMENT HELPER
//  * ------------------------------------------------- */
// // Generates random increment: 0.1, 0.2, 0.3, 0.4, 0.5
// static float random_increment()
// {
//     int r = random(1, 6);   // 1 to 5
//     return r * 0.1f;
// }

// /* -------------------------------------------------
//  * METER CONFIG & REGISTER DEFINITIONS
//  * ------------------------------------------------- */

// MeterConfig_t sunstarConfig;

// Sunstar_t Sunstar_register_details[MAX_SUNSTAR_REGISTERS] =
// {
//     {"Power Consumption", 188, "V30", 1000, INT},
//     {"DG Consumption",    189, "V31", 1000, INT},
//     {"Balance Amount",    162, "V37", 100,  INT}
// };

// /* -------------------------------------------------
//  * INITIALIZATION (call once in setup)
//  * ------------------------------------------------- */
// void initSunstarSimulation()
// {
//     randomSeed(esp_random());   // ESP32 hardware RNG
//     last_update_time = millis();
// }

// /* -------------------------------------------------
//  * READ / SIMULATE SUNSTAR DATA
//  * ------------------------------------------------- */
// void readSunstar()
// {
//     unsigned long current_time = millis();

//     /* ---- Update values every 1.5 hours ---- */
//     if ((current_time - last_update_time) >= UPDATE_INTERVAL_MS)
//     {
//         float inc_power = random_increment();   // 0.1–0.5
//         float inc_dg    = inc_power * 0.9f;      // DG slightly lower

//         simulated_power_consumption += inc_power;
//         simulated_dg_consumption    += inc_dg;

//         last_update_time = current_time;
//     }

//     /* ---- Populate ELM register values ---- */
//     for (int i = 0; i < MAX_SUNSTAR_REGISTERS; i++)
//     {
//         if (strcmp(Sunstar_register_details[i].name,
//                    "Power Consumption") == 0)
//         {
//             elm_max_slaves_array[0].elm_reg_val[i] =
//                 simulated_power_consumption;
//         }
//         else if (strcmp(Sunstar_register_details[i].name,
//                         "DG Consumption") == 0)
//         {
//             elm_max_slaves_array[0].elm_reg_val[i] =
//                 simulated_dg_consumption;
//         }
//         else if (strcmp(Sunstar_register_details[i].name,
//                         "Balance Amount") == 0)
//         {
//             elm_max_slaves_array[0].elm_reg_val[i] = 500.0f;
//         }
//         else
//         {
//             elm_max_slaves_array[0].elm_reg_val[i] = 0.0f;
//         }
//     }
// }


#include "Sunstar.h"
#include "handleRS485.h"

/* -------------------------------------------------
 * SIMULATION CONFIG
 * ------------------------------------------------- */

// Update interval per slave
static const unsigned long UPDATE_INTERVAL_MS = 60UL * 1000UL;

/* -------------------------------------------------
 * PER SLAVE SIMULATION STATE
 * ------------------------------------------------- */

static unsigned long last_update_time[MAX_SLAVES];

static float sim_grid_consumption[MAX_SLAVES];
static float sim_dg_consumption[MAX_SLAVES];

/* -------------------------------------------------
 * RANDOM INCREMENT HELPER
 * ------------------------------------------------- */

static float random_increment()
{
    int r = random(1, 6);   // 1 to 5
    return r * 0.1f;        // 0.1 to 0.5
}

/* -------------------------------------------------
 * METER CONFIG & REGISTER DEFINITIONS
 * ------------------------------------------------- */

MeterConfig_t sunstarConfig;

Sunstar_t Sunstar_register_details[MAX_SUNSTAR_REGISTERS] =
{
    {"Power Consumption", 188, "V30", 1000, INT},   // GRID
    {"DG Consumption",    189, "V31", 1000, INT},   // DG
    {"Balance Amount",    162, "V37", 100,  INT}
};

/* -------------------------------------------------
 * INITIALIZATION (CALL IN SETUP)
 * ------------------------------------------------- */

void initSunstarSimulation()
{
    randomSeed(esp_random());

    for(int i=0; i<MAX_SLAVES; i++)
    {
        last_update_time[i] = millis();

        sim_grid_consumption[i] = 0.5f + (random(1,5) * 0.1f);
        sim_dg_consumption[i]   = 0.3f + (random(1,5) * 0.1f);
    }
}

/* -------------------------------------------------
 * MULTI SLAVE SIMULATION READ
 * ------------------------------------------------- */

void readSunstar()
{
    unsigned long current_time = millis();

    for(int i = 0; i < MAX_SLAVES; i++)
    {
        uint8_t sun_slaveid = sunstarConfig.slaveID[i];

        if(sun_slaveid == 0) continue;

        /* ---- Update consumption per slave ---- */
        if ((current_time - last_update_time[i]) >= UPDATE_INTERVAL_MS)
        {
            float inc_grid = random_increment();
            float inc_dg   = inc_grid * 0.85f;   // DG slightly lower

            sim_grid_consumption[i] += inc_grid;
            sim_dg_consumption[i]   += inc_dg;

            last_update_time[i] = current_time;

            logMessage(INFO,
                "[SIM SUNSTAR] Slave=%u Grid=%.3f DG=%.3f (+%.2f)",
                sun_slaveid,
                sim_grid_consumption[i],
                sim_dg_consumption[i],
                inc_grid);
        }

        /* ---- Populate ELM Register Array ---- */
        for (int j = 0; j < MAX_SUNSTAR_REGISTERS; j++)
        {
            if (strcmp(Sunstar_register_details[j].name,
                       "Power Consumption") == 0)
            {
                elm_max_slaves_array[i].elm_reg_val[j] =
                    sim_grid_consumption[i];
            }
            else if (strcmp(Sunstar_register_details[j].name,
                            "DG Consumption") == 0)
            {
                elm_max_slaves_array[i].elm_reg_val[j] =
                    sim_dg_consumption[i];
            }
            else if (strcmp(Sunstar_register_details[j].name,
                            "Balance Amount") == 0)
            {
                elm_max_slaves_array[i].elm_reg_val[j] =
                    500.0f;
            }
            else
            {
                elm_max_slaves_array[i].elm_reg_val[j] = 0.0f;
            }
        }
    }
}

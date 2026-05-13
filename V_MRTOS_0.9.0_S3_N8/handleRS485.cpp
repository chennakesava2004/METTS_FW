
#include "handleRS485.h"


error_counter_t error_counter;


float readAccumax(uint16_t reg1, uint16_t reg2) 
{
  uint32_t combined = (reg2 << 16 ) | reg1;
  
  float result;
  memcpy(&result, &combined, sizeof(result));
  return result;
}

float handleFloatInverse(const char* register_name) 
{
    if (register_name == nullptr) 
    {
        return 0;
    }

    
    if(register_name == "Current Flow")
    {
         uint16_t cflow_2= node.getResponseBuffer(0);
         uint16_t cflow_1 = node.getResponseBuffer(1);
         float flowValue = readAccumax(cflow_1, cflow_2);
         return flowValue;
    }
    else if(register_name == "Totalizer 1")
    {
         uint16_t tot1_msb = node.getResponseBuffer(2);
         uint16_t tot1_lsb = node.getResponseBuffer(3);
         float tot1_value = readAccumax(tot1_lsb,tot1_msb);
         return tot1_value;
    }  
    else if(register_name == "Totalizer 2")
    {
        uint16_t tot2_msb = node.getResponseBuffer(4);
        uint16_t tot2_lsb = node.getResponseBuffer(5);
        float tot2_value = readAccumax(tot2_lsb,tot2_msb);
        return tot2_value;
    }
}

uint32_t handleInt()
{
    uint32_t combined = (node.getResponseBuffer(0) << 16) | node.getResponseBuffer(1);

    return combined;
}

uint16_t handleBigEndian(const char* register_name)
{  
    if(register_name == nullptr)
    {
        return 0;
    }


    if(register_name == "Total Flow")
    {
        uint16_t tot_flow = node.getResponseBuffer(1);
        return tot_flow;
    }
    else if(register_name == "Instant Flow")
    {
        uint16_t inst_flow = node.getResponseBuffer(3);
        return inst_flow;
    }
}

// float handleBigEndiandn50(const char* register_name)
// {  
//     if(register_name == nullptr)
//     {
//         return 0;
//     }


//     if(register_name == "Total Flow")
//     {
//         float tot_flow = node.getResponseBuffer(0);
//         return tot_flow;
//     }
//     else if(register_name == "Instant Flow")
//     {
//         float inst_flow = node.getResponseBuffer(2);
//         return inst_flow;
//     }
// }

// float handleBigEndiandn50(const char* register_name)
// {
//     if (register_name == NULL) {
//         return 0.0f;
//     }

//     uint16_t reg0, reg1;
//     uint32_t raw;
//     float result = 0.0f;

//     if (strcmp(register_name, "Total Flow") == 0) {
//         reg0 = node.getResponseBuffer(0);
//         reg1 = node.getResponseBuffer(1);
//     }
//     else if (strcmp(register_name, "Instant Flow") == 0) {
//         reg0 = node.getResponseBuffer(2);
//         reg1 = node.getResponseBuffer(3);
//     }
//     else {
//         return 0.0f;  // Default for unknown register
//     }

//     // Combine the two registers as big-endian
//     raw = ((uint32_t)reg0 << 16) | reg1;

//     // Convert raw 32-bit int to float
//     memcpy(&result, &raw, sizeof(result));

//     return result;
// }

float handleBigEndiandn50(const char* register_name) {
    if (register_name == nullptr) {
        return 0.0f;
    }

    uint16_t lo = node.getResponseBuffer(0);  // LO first
    uint16_t hi = node.getResponseBuffer(1);  // HI second

    logMessage(INFO, "%s - LO: 0x%04X, HI: 0x%04X", register_name, lo, hi);

    // DCBA (LO first, then HI)
    uint8_t bytes[4] = {
        (uint8_t)(lo & 0xFF),      // D
        (uint8_t)(lo >> 8),        // C
        (uint8_t)(hi & 0xFF),      // B
        (uint8_t)(hi >> 8)         // A
    };

    float value;
    memcpy(&value, bytes, sizeof(float));

    logMessage(INFO, "[%s] Float Value (DCBA - DN50): %.3f", register_name, value);
    return value;
}

float handleCumulativeFlow(const char* register_name, uint8_t slaveid) 
{
    if (register_name == nullptr) 
    {
        return 0;
    }

    // Handling the Cumulative Flow registers (MSB + LSB)
    if (register_name == "Cumulative Flow")
    {
        uint16_t msb = node.getResponseBuffer(0);  // Read MSB of Cumulative Flow
        uint16_t lsb = node.getResponseBuffer(1);  // Read LSB of Cumulative Flow

        uint32_t combined = ((uint32_t)msb << 16) | lsb;  // Combine MSB and LSB to form 32-bit value
        float cumulativeFlow = (float)combined;  // Convert to float if needed

        return cumulativeFlow;
    }

    return 0.0f;
}

float handleInstantaneousFlow(const char* register_name, uint8_t slaveid) 
{
    if (register_name == nullptr) 
    {
        return 0;
    }

    if (register_name == "Instantaneous Flow")
    {
        uint16_t flow = node.getResponseBuffer(0);  // Read Instantaneous Flow register (0x805)
        float instantaneousFlow = (float)flow;     // Convert the 16-bit value to float
        return instantaneousFlow;
    }

    return 0.0f;
}


void handleErrorcount(DeviceType dev, uint8_t index)
{
     switch(dev)
     {
         case SUNSTAR:
             error_counter.elm_read_fail[index]++;
             break;


        case ACCUMAX:
              error_counter.wtmamax_read_fail[index]++;
             break;

        case LABTECH:
             error_counter.wtmltech_read_fail[index]++;
             break;
        
        case LABTECHDN50:
             error_counter.wtmltechdn50_read_fail[index]++;
             break;

        case EFEX:
             error_counter.wtmefex_read_fail[index]++;
             break; 

        default:
             logMessage(ERROR,"Invalid Device type");
             break;
     }
}

float readModbus(const char* reg_name, uint16_t address, uint8_t slave_index, uint8_t bytes, DataType type, DeviceType Device, uint8_t slaveid)
{
    if(reg_name == nullptr)
    {
        return 0;
    }

    uint16_t result = node.readHoldingRegisters(address, bytes);

    if(result == node.ku8MBSuccess)
    {
        float returnValue = 0.0f;

        switch(type) 
        {
            case FLOAT_INV:
                returnValue = handleFloatInverse(reg_name);
                break;

            case INT:
                returnValue = handleInt();
                break;

            case BIG_ENDIAN_TYPE:
                returnValue = handleBigEndian(reg_name);
                break;
            
            case BIG_ENDIAN_TYPE_DN50:
                returnValue = handleBigEndiandn50(reg_name);
                break;

            case FLOAT_TYPE:
                if (strcmp(reg_name, "Cumulative Flow") == 0)
                {
                    returnValue = handleCumulativeFlow(reg_name, slaveid);  // Handle Cumulative Flow
                }
                else if (strcmp(reg_name, "Instantaneous Flow") == 0)
                {
                    returnValue = handleInstantaneousFlow(reg_name, slaveid);  // Handle Instantaneous Flow
                }
                break;

            default:
                logMessage(ERROR,"Invalid Data type");
                return 0.0f;
        }

        // logMessage(INFO, "%s(%u): %0.2f", reg_name, slaveid, returnValue);
        return returnValue;
    }
    else
    {
        // logMessage(ERROR,"%s fail(%u): %X", reg_name, slaveid, result);
        handleErrorcount(Device, slave_index);
        return 0.0f;
    }
}

void initializeModbus(uint8_t deviceid)
{
      node.begin(deviceid, Serial2);
      node.preTransmission(pretransmission);
      node.postTransmission(posttransmission);
}

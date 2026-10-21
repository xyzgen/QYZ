#ifndef __AIOT_MQTT_SIGN_H
#define __AIOT_MQTT_SIGN_H

#ifdef __cplusplus
extern "C" {
#endif
int aiotMqttSign(const char *productKey, const char *deviceName, const char *deviceSecret, 
                     char clientId[150], char username[64], char password[65]);

#ifdef __cplusplus
}
#endif

#endif /* __AIOT_MQTT_SIGN_H */


#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* Définitions UDS */
#define UDS_SESSION_DEFAULT             0x01
#define UDS_SESSION_EXTENDED            0x03

#define NRC_SERVICE_NOT_SUPPORTED       0x11
#define NRC_SUBFUNCTION_NOT_SUPPORTED   0x12
#define NRC_REQUEST_OUT_OF_RANGE        0x31

typedef struct {
    uint32_t id;
    uint8_t length;
    uint8_t data[8];
} CanMessage_t;

QueueHandle_t canRxQueue; // Testeur -> ECU
QueueHandle_t canTxQueue; // ECU -> Testeur

/* ==========================================================================
 * COUCHE ISO-TP (TX) : Segmentation automatique Single Frame / Multi-Frame
 * ========================================================================== */
void IsoTp_Send(uint32_t target_id, uint8_t *payload, uint16_t length) {
    CanMessage_t txMsg;
    txMsg.id = target_id;
    txMsg.length = 8;

    if (length <= 7) {
        // --- SINGLE FRAME ---
        txMsg.data[0] = 0x00 | (uint8_t)length;
        for (int i = 0; i < length; i++) txMsg.data[1 + i] = payload[i];
        for (int i = length + 1; i < 8; i++) txMsg.data[i] = 0xAA; // Padding

        printf("[ISO-TP TX] Single Frame (%d octets)\n", length);
        xQueueSend(canTxQueue, &txMsg, portMAX_DELAY);
    } else {
        // --- FIRST FRAME ---
        txMsg.data[0] = 0x10 | (uint8_t)((length >> 8) & 0x0F);
        txMsg.data[1] = (uint8_t)(length & 0xFF);
        for (int i = 0; i < 6; i++) txMsg.data[2 + i] = payload[i];

        printf("[ISO-TP TX] First Frame (Total: %d octets). Attente Flow Control...\n", length);
        xQueueSend(canTxQueue, &txMsg, portMAX_DELAY);

        // --- ATTENTE FLOW CONTROL ---
        CanMessage_t rxMsg;
        if (xQueueReceive(canRxQueue, &rxMsg, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if ((rxMsg.data[0] & 0xF0) == 0x30) {
                uint16_t bytes_sent = 6;
                uint8_t seq_num = 1;

                // --- CONSECUTIVE FRAMES ---
                while (bytes_sent < length) {
                    txMsg.data[0] = 0x20 | (seq_num & 0x0F);
                    for (int i = 0; i < 7; i++) {
                        if (bytes_sent < length) {
                            txMsg.data[1 + i] = payload[bytes_sent++];
                        } else {
                            txMsg.data[1 + i] = 0xAA;
                        }
                    }
                    xQueueSend(canTxQueue, &txMsg, portMAX_DELAY);
                    printf("[ISO-TP TX] Consecutive Frame %X (%d/%d octets)\n", seq_num & 0x0F, bytes_sent, length);
                    seq_num++;
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
            } else {
                printf("[ISO-TP TX] ERREUR : Flow Control invalide.\n");
            }
        } else {
            printf("[ISO-TP TX] TIMEOUT : Pas de Flow Control recu.\n");
        }
    }
}

/* Fonction utilitaire pour envoyer un code d'erreur NRC (0x7F) */
void Uds_SendNrc(uint8_t serviceId, uint8_t nrcCode) {
    uint8_t nrc[3] = { 0x7F, serviceId, nrcCode };
    printf("[ECU] Erreur -> Envoi NRC 0x%02X pour service 0x%02X\n", nrcCode, serviceId);
    IsoTp_Send(0x7E8, nrc, 3);
}

/* ==========================================================================
 * COUCHE APPLICATION UDS (ECU)
 * ========================================================================== */
void UdsTask(void *pvParameters) {
    (void)pvParameters;
    CanMessage_t msgIn;
    uint8_t currentSession = UDS_SESSION_DEFAULT;
    uint8_t reponse_vin[20] = {
        0x62, 0xF1, 0x90,
        'V','F','1','1','2','3','4','5','6','7','8','9','0','A','B','C','D'
    };

    while (1) {
        if (xQueueReceive(canRxQueue, &msgIn, portMAX_DELAY) == pdTRUE) {
            if (msgIn.id == 0x7E0 && (msgIn.data[0] >> 4) == 0) {
                uint8_t sid = msgIn.data[1];

                switch (sid) {
                    case 0x10: { // DiagnosticSessionControl
                        uint8_t subFunc = msgIn.data[2];
                        if (subFunc == UDS_SESSION_DEFAULT || subFunc == UDS_SESSION_EXTENDED) {
                            currentSession = subFunc;
                            printf("[ECU] Changement de session -> 0x%02X\n", currentSession);
                            uint8_t rep[6] = { 0x50, subFunc, 0x00, 0x32, 0x01, 0xF4 };
                            IsoTp_Send(0x7E8, rep, 6);
                        } else {
                            Uds_SendNrc(sid, NRC_SUBFUNCTION_NOT_SUPPORTED);
                        }
                        break;
                    }

                    case 0x22: { // ReadDataByIdentifier
                        uint16_t did = ((uint16_t)msgIn.data[2] << 8) | msgIn.data[3];
                        if (did == 0xF190) {
                            printf("[ECU] Lecture DID 0xF190 (VIN) [Session=0x%02X]\n", currentSession);
                            IsoTp_Send(0x7E8, reponse_vin, 20);
                        } else {
                            Uds_SendNrc(sid, NRC_REQUEST_OUT_OF_RANGE);
                        }
                        break;
                    }

                    case 0x3E: { // TesterPresent
                        if (msgIn.data[2] == 0x00) {
                            printf("[ECU] TesterPresent recu -> Connexion maintenue\n");
                            uint8_t rep[2] = { 0x7E, 0x00 };
                            IsoTp_Send(0x7E8, rep, 2);
                        } else {
                            Uds_SendNrc(sid, NRC_SUBFUNCTION_NOT_SUPPORTED);
                        }
                        break;
                    }

                    default:
                        Uds_SendNrc(sid, NRC_SERVICE_NOT_SUPPORTED);
                        break;
                }
            }
        }
    }
}

/* ==========================================================================
 * TESTEUR (Valise de diagnostic avec réassemblage ISO-TP RX)
 * ========================================================================== */
void Tester_SendRequest(uint8_t *req, uint8_t reqLen) {
    CanMessage_t msgOut, msgIn;
    uint8_t rxBuf[64];
    uint16_t total_len = 0;

    // 1. Envoi de la requête (Single Frame)
    msgOut.id = 0x7E0;
    msgOut.length = 8;
    msgOut.data[0] = 0x00 | (reqLen & 0x0F);
    for (int i = 0; i < reqLen; i++) msgOut.data[1 + i] = req[i];
    for (int i = reqLen + 1; i < 8; i++) msgOut.data[i] = 0x00;

    xQueueSend(canRxQueue, &msgOut, portMAX_DELAY);

    // 2. Réception et décodage ISO-TP
    if (xQueueReceive(canTxQueue, &msgIn, pdMS_TO_TICKS(1000)) == pdTRUE) {
        uint8_t pci = msgIn.data[0] >> 4;

        if (pci == 0) { // Single Frame
            total_len = msgIn.data[0] & 0x0F;
            for (int i = 0; i < total_len; i++) rxBuf[i] = msgIn.data[1 + i];

            printf("[TESTEUR] Reponse SF (%d octets) : ", total_len);
            for (int i = 0; i < total_len; i++) printf("%02X ", rxBuf[i]);
            printf("\n");
        }
        else if (pci == 1) { // First Frame -> Réassemblage multi-trames
            total_len = ((msgIn.data[0] & 0x0F) << 8) | msgIn.data[1];
            if (total_len >= sizeof(rxBuf)) return;

            uint16_t received = 0;
            for (int i = 0; i < 6 && received < total_len; i++) {
                rxBuf[received++] = msgIn.data[2 + i];
            }

            // Envoi du Flow Control (Clear To Send)
            msgOut.id = 0x7E0;
            msgOut.data[0] = 0x30; msgOut.data[1] = 0x00; msgOut.data[2] = 0x00;
            xQueueSend(canRxQueue, &msgOut, portMAX_DELAY);

            // Réception des Consecutive Frames
            while (received < total_len) {
                if (xQueueReceive(canTxQueue, &msgIn, pdMS_TO_TICKS(1000)) == pdTRUE) {
                    if ((msgIn.data[0] >> 4) == 2) {
                        for (int i = 0; i < 7 && received < total_len; i++) {
                            rxBuf[received++] = msgIn.data[1 + i];
                        }
                    }
                }
            }
            rxBuf[received] = '\0';
            printf("[TESTEUR] Reponse Multi-Frame reassemblee (%d octets) -> VIN = %s\n", total_len, &rxBuf[3]);
        }
    } else {
        printf("[TESTEUR] TIMEOUT : Aucune reponse de l'ECU.\n");
    }
}

void CanRxTask(void *pvParameters) {
    (void)pvParameters;

    uint8_t req_session[2]  = { 0x10, 0x03 };       // Extended Session
    uint8_t req_vin[3]      = { 0x22, 0xF1, 0x90 }; // Read VIN
    uint8_t req_present[2]  = { 0x3E, 0x00 };       // Tester Present
    uint8_t req_bad_did[3]  = { 0x22, 0x12, 0x34 }; // DID inconnu (NRC 0x31)
    uint8_t req_bad_sid[2]  = { 0x99, 0x00 };       // Service inconnu (NRC 0x11)

    while (1) {
        printf("\n================ SCENARIO DE DIAGNOSTIC ================\n");

        printf("\n--- Etape 1 : Ouverture Session Etendue (0x10 0x03) ---\n");
        Tester_SendRequest(req_session, 2);
        vTaskDelay(pdMS_TO_TICKS(1000));

        printf("\n--- Etape 2 : Lecture du VIN (0x22 0xF1 0x90) ---\n");
        Tester_SendRequest(req_vin, 3);
        vTaskDelay(pdMS_TO_TICKS(1000));

        printf("\n--- Etape 3 : Maintien connexion (0x3E 0x00) ---\n");
        Tester_SendRequest(req_present, 2);
        vTaskDelay(pdMS_TO_TICKS(1000));

        printf("\n--- Etape 4 : Test DID invalide (0x22 0x12 0x34) ---\n");
        Tester_SendRequest(req_bad_did, 3);
        vTaskDelay(pdMS_TO_TICKS(1000));

        printf("\n--- Etape 5 : Test Service inconnu (0x99) ---\n");
        Tester_SendRequest(req_bad_sid, 2);
        vTaskDelay(pdMS_TO_TICKS(4000));
    }
}

int main(void) {
    canRxQueue = xQueueCreate(10, sizeof(CanMessage_t));
    canTxQueue = xQueueCreate(10, sizeof(CanMessage_t));
    if (canRxQueue != NULL && canTxQueue != NULL) {
        xTaskCreate(CanRxTask, "Tester", configMINIMAL_STACK_SIZE, NULL, tskIDLE_PRIORITY + 1, NULL);
        xTaskCreate(UdsTask, "ECU", configMINIMAL_STACK_SIZE, NULL, tskIDLE_PRIORITY + 2, NULL);
        vTaskStartScheduler();
    }
    return 0;
}

/* Hooks FreeRTOS requis par le port POSIX */
void vApplicationMallocFailedHook(void) { while (1); }
void vAssertCalled(const char * const pcFileName, unsigned long ulLine) { (void)pcFileName; (void)ulLine; while (1); }
void vApplicationIdleHook(void) {}
void vApplicationTickHook(void) {}
void vApplicationStackOverflowHook(void *pxTask, char *pcTaskName) { (void)pxTask; (void)pcTaskName; while (1); }
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize) {
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize) {
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
void vApplicationDaemonTaskStartupHook(void) {}

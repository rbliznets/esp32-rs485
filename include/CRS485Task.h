/*!
	\file
	\brief Класс управления RS485 через UART.
	\authors Близнец Р.А. (r.bliznets@gmail.com)
	\version 1.1.0.0
	\date 22.11.2023
*/

#pragma once

#include "sdkconfig.h"
#include "CBaseTask.h"
#include "CSoftwareTimer.h"
#include "CRS485Bus.h"

#include "esp_pm.h"
#include "driver/uart.h"
#include <list>

#define RS485_TX_BUF (4*1024) ///< Размер буфера UART на передачу.
#define RS485_RX_BUF (4*1024) ///< Размер буфера UART на прием.
#define RS485_EVEN_BUF (20) ///< Размер очереди UART.

#define RS485_DATA_BUF (RS485_RX_BUF) ///< Максимальный размер принимаемого пакета.

/// Режим работы по умолчанию: задаётся опцией RS485_COLLISION_DETECT.
#ifdef CONFIG_RS485_COLLISION_DETECT
#define RS485_MODE_DEFAULT (UART_MODE_RS485_COLLISION_DETECT)
#else
#define RS485_MODE_DEFAULT (UART_MODE_RS485_HALF_DUPLEX)
#endif

#define RS485_ECHO_CHUNK (256)	///< Размер части сообщения, после которой сверяется её эхо с линии.
#define RS485_ECHO_TIMEOUT (50) ///< Время ожидания эха части сообщения, мс.
#define RS485_RETRY_MAX (5)		///< Число попыток передачи сообщения при коллизиях.

#ifdef CONFIG_ESP_TASK_WDT
#if CONFIG_ESP_TASK_WDT_TIMEOUT_S >= 3
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS((CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000) / 3)
#else
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS(500)
#endif
#else
#define TASK_MAX_BLOCK_TIME portMAX_DELAY
#endif

#define MSG_END_TASK (0)  ///< Код команды завершения задачи.
#define MSG_SEND_DATA (1) ///< Код команды отправки данных.
#define MSG_485_TIMEOUT (2)
#define MSG_SEND_REPLY (3) ///< Код команды отправки ответа на принятую команду.
#define MSG_NO_REPLY (4)   ///< Код команды: ответа на принятые данные не будет.

/*
 * Параметры задач
 */
#define RS485TASK_NAME "rs485"		   ///< Имя задачи для отладки.
#define RS485TASK_STACKSIZE (3 * 1024) ///< Размер стека задачи (296).
#define RS485TASK_LENGTH (30)		   ///< Длина приемной очереди задачи.

/// Функция события приема данных.
/*!
 * \param[in] data данные.
 * \param[in] size размер данных.
 */
typedef void onDataRx(char *data, size_t size);

/// Функция события ошибки приёма (ошибка кадра, обрыв, переполнение): принятое до неё недостоверно.
typedef void onRxError();

/// @brief Конфигурация драйвера rs-485
struct SRS485Config
{
	onDataRx *onUartDataRx = nullptr; ///< Функция события приема данных

	uint8_t cpu = 1;   ///< Номер ядра процессора.
	uint8_t prior = 3; ///< Приоритет задачи.

	uart_port_t port = UART_NUM_0;					///< Номер UART.
	uart_mode_t mode = RS485_MODE_DEFAULT;			///< Режим работы
	int8_t pin_tx = 43;								///< Номер вывода TX
	int8_t pin_rx = 44;								///< Номер вывода RX
	int8_t pin_de = 40;								///< Номер вывода DE
#if CONFIG_PM_ENABLE
	uint32_t blockSleep = 0;
#endif
	onRxError *onUartRxError = nullptr; ///< Функция события ошибки приёма
	/// Строка, передаваемая перед повтором после коллизии (режим UART_MODE_RS485_COLLISION_DETECT):
	/// закрывает у приёмника кадр, оставшийся незавершённым от оборванной передачи.
	const char *abortMark = nullptr;
};

/// Класс управления RS485 через UART.
class CRS485Task : public CBaseTask
{
protected:
#if CONFIG_PM_ENABLE
	esp_pm_lock_handle_t mPMLock; ///< флаг запрета на понижение частоты CPU
	CSoftwareTimer *mRS485Timer = nullptr;
	bool mLock = false;
#endif
	SRS485Config mConfig; ///< Конфигурация драйвера rs-485

	QueueSetHandle_t mQueueSet; ///< набор очередей
	QueueHandle_t m_uart_queue; ///< очередь UART
	char mBuf[RS485_DATA_BUF];	///< буфер принятого пакета

	bool mRun = false; ///< Флаг работы UART
	/// Включить UART.
	void initUart();
	/// Выключить UART.
	void deinitUart();

	/// Сообщение, ожидающее свободной линии.
	struct STxItem
	{
		void *data;	   ///< Данные.
		uint16_t size; ///< Размер данных.
		uint16_t tries; ///< Число передач, сорванных коллизией.
		int64_t time;  ///< Время постановки в очередь, мкс.
	};
	CRS485Bus mBus;				 ///< Арбитраж линии (режимы RS485)
	std::list<STxItem> mReplies; ///< Ответы на команды, ожидающие передачи
	std::list<STxItem> mEvents;	 ///< Сообщения без запроса, ожидающие передачи

	int64_t mRxError = 0;		 ///< Время ошибки приёма, о которой ещё не сообщено (0 — нет), мкс
	bool mAborted = false;		 ///< Последняя передача оборвана коллизией

	/// Обработать одно событие UART.
	void uartEvent();
	/// Ошибка приёма.
	/*!
	  \param[in] lost true — принятые данные потеряны, сообщить сразу; false — сообщить после паузы на линии.
	*/
	void rxError(bool lost);
	/// Обработать одно сообщение задачи.
	/*!
	  \return false, если задачу надо завершить.
	*/
	bool taskMessage();
	/// Занята ли линия прямо сейчас.
	bool isLineActive();
	/// Передать ожидающее сообщение, если линия свободна.
	/*!
	  \return время до следующей попытки в тиках.
	*/
	TickType_t transmit();
	/// Передать данные, сверяя их с тем, что вернулось с линии (режим UART_MODE_RS485_COLLISION_DETECT).
	/*!
	  \param[in] data данные.
	  \param[in] length размер данных.
	  \return false, если передача наложилась на чужую.
	*/
	bool sendChecked(const char *data, size_t length);

	/// Функция задачи.
	virtual void run() override;

	using CBaseTask::sendCmd;

public:
	/// Конструктор.
	/*!
	  \param[in] cfg Указатель на конфигурация драйвера.
	*/
	CRS485Task(SRS485Config *cfg);

	/// Деструктор.
	virtual ~CRS485Task();

	/// Послать данные в UART.
	/*!
	  \param[in] data данные.
	  \param[in] size размер данных.
	  \param[in] xTicksToWait Время ожидания в тиках.
	  \param[in] reply true — ответ на принятую команду: передаётся раньше сообщений без запроса.
	  \return true в случае успеха.
	*/
	bool sendData(char *data, size_t size, TickType_t xTicksToWait = 1, bool reply = false);

	/// Сообщить, что ответа на принятые данные не будет.
	/*!
	  После приёма сообщения без запроса придерживаются до ответа. Если ответа нет,
	  этот вызов отпускает их сразу, не дожидаясь RS485_REPLY_US.
	  \return true в случае успеха.
	*/
	inline bool noReply() { return sendCmd(MSG_NO_REPLY); };
};

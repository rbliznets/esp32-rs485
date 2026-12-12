/*!
	\file
	\brief Класс управления RS485 через UART.
	\authors Близнец Р.А. (r.bliznets@gmail.com)
	\version 1.1.0.0
	\date 22.11.2023
*/

#include "CRS485Task.h"
#include "CTrace.h"
#include "driver/gpio.h"
#include "driver/uart_wakeup.h"
#include "hal/uart_ll.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_random.h"
#include <cstring>

static const char *TAG = "CRS485Task";

CRS485Task::CRS485Task(SRS485Config *cfg) : CBaseTask()
{
	std::memcpy(&mConfig, cfg, sizeof(SRS485Config));
	// Подписка на task watchdog: ожидание в цикле ограничено TASK_MAX_BLOCK_TIME
	mWdtSubscribe = true;
	mQueueSet = xQueueCreateSet(RS485TASK_LENGTH + RS485_EVEN_BUF);

#if CONFIG_PM_ENABLE
	esp_pm_lock_create(ESP_PM_APB_FREQ_MAX, 0, "rs485", &mPMLock);
#endif
	CBaseTask::init(RS485TASK_NAME, RS485TASK_STACKSIZE, mConfig.prior, RS485TASK_LENGTH, mConfig.cpu);
}

CRS485Task::~CRS485Task()
{
	sendCmd(MSG_END_TASK);
	waitForExit();

	vQueueDelete(mQueueSet);
#if CONFIG_PM_ENABLE
	esp_pm_lock_delete(mPMLock);
#endif
}

void CRS485Task::initUart()
{
	if (!mRun)
	{
		uart_config_t uart_config = {};
		uart_config.baud_rate = 115200;
		uart_config.data_bits = UART_DATA_8_BITS;
		uart_config.parity = UART_PARITY_DISABLE;
		uart_config.stop_bits = UART_STOP_BITS_1;
		uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
		uart_config.rx_flow_ctrl_thresh = 3;
		uart_config.source_clk = UART_SCLK_DEFAULT;
		int intr_alloc_flags = 0;

#if CONFIG_UART_ISR_IN_IRAM
		intr_alloc_flags = ESP_INTR_FLAG_IRAM;
#endif

#if CONFIG_PM_ENABLE
		esp_pm_lock_acquire(mPMLock);
		mLock = true;
		if (mConfig.blockSleep > 0)
		{
			if (mRS485Timer == nullptr)
				mRS485Timer = new CSoftwareTimer(0, MSG_485_TIMEOUT);
		}
#endif
		ESP_ERROR_CHECK(uart_driver_install(mConfig.port, RS485_RX_BUF, RS485_TX_BUF, RS485_EVEN_BUF, &m_uart_queue, intr_alloc_flags));
		xQueueAddToSet(m_uart_queue, mQueueSet);
		ESP_ERROR_CHECK(uart_param_config(mConfig.port, &uart_config));
		ESP_ERROR_CHECK(uart_set_rx_timeout(mConfig.port, 1));
		if (mConfig.mode == UART_MODE_UART)
		{
			ESP_ERROR_CHECK(uart_set_pin(mConfig.port, mConfig.pin_tx, mConfig.pin_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
			if (mConfig.pin_de >= 0)
			{
				gpio_config_t io_conf = {BIT64(mConfig.pin_de), GPIO_MODE_OUTPUT, GPIO_PULLUP_ENABLE, GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE};
				gpio_config(&io_conf);
				gpio_set_level((gpio_num_t)mConfig.pin_de, 1);
			}
		}
		else if (mConfig.mode == UART_MODE_RS485_COLLISION_DETECT)
		{
			// В этом режиме драйвер сигналом RTS не управляет: DE ведёт аппаратный DTR.
			ESP_ERROR_CHECK(uart_set_pin(mConfig.port, mConfig.pin_tx, mConfig.pin_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, mConfig.pin_de, UART_PIN_NO_CHANGE));
		}
		else
		{
			ESP_ERROR_CHECK(uart_set_pin(mConfig.port, mConfig.pin_tx, mConfig.pin_rx, mConfig.pin_de, UART_PIN_NO_CHANGE));
		}
		ESP_ERROR_CHECK(uart_set_mode(mConfig.port, mConfig.mode));
		ESP_ERROR_CHECK(uart_flush(mConfig.port));
		mRun = true;

#if CONFIG_PM_ENABLE
		if (mConfig.blockSleep > 0)
		{
			uart_wakeup_cfg_t cfg = {UART_WK_MODE_ACTIVE_THRESH, 3};
			uart_wakeup_setup(mConfig.port, &cfg);
			mRS485Timer->start(this, ETimerEvent::SendBack, pdMS_TO_TICKS(mConfig.blockSleep));
		}
#endif
		// LOG("CRS485Task Run");
	}
}

void CRS485Task::deinitUart()
{
	if (mRun)
	{
		xQueueRemoveFromSet(m_uart_queue, mQueueSet);

		ESP_ERROR_CHECK(uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(150)));
		ESP_ERROR_CHECK(uart_driver_delete(mConfig.port));
#if CONFIG_PM_ENABLE
		if (mRS485Timer != nullptr)
		{
			delete mRS485Timer;
			mRS485Timer = nullptr;
		}
		if (mConfig.blockSleep > 0)
			uart_wakeup_clear(mConfig.port, UART_WK_MODE_ACTIVE_THRESH);
#endif
		vTaskDelay(pdMS_TO_TICKS(10));
		mRun = false;
#if CONFIG_PM_ENABLE
		if (mLock)
		{
			esp_pm_lock_release(mPMLock);
			mLock = false;
		}
#endif
		if (mConfig.pin_de >= 0)
			gpio_set_direction((gpio_num_t)mConfig.pin_de, GPIO_MODE_DISABLE);

		// LOG("CRS485Task Stop");
	}
}

void CRS485Task::rxError(bool lost)
{
	int64_t now = esp_timer_get_time();
	mBus.onActivity(now);
	if (lost)
	{
		mRxError = 0;
		if (mConfig.onUartRxError != nullptr)
			mConfig.onUartRxError();
	}
	else
	{
		mRxError = now;
	}
}

void CRS485Task::uartEvent()
{
	uart_event_t event;
	int read_len;
	int64_t now;
	if (xQueueReceive(m_uart_queue, &event, 0) != pdTRUE)
		return;

	switch (event.type)
	{
	case UART_DATA:
#if CONFIG_PM_ENABLE
		if (mConfig.blockSleep > 0)
		{
			if (mRS485Timer != nullptr)
				mRS485Timer->stop();
		}
#endif
		now = esp_timer_get_time();
		while (event.size > 0)
		{
			if (event.size <= sizeof(mBuf))
			{
				read_len = uart_read_bytes(mConfig.port, mBuf, event.size, 0);
			}
			else
			{
				read_len = uart_read_bytes(mConfig.port, mBuf, sizeof(mBuf), 0);
			}
			if (read_len > 0)
			{
				// Событие без данных - от собственного эха, уже вычитанного в sendChecked()
				mBus.onRx(now);
				event.size -= read_len;
				if (mConfig.onUartDataRx != nullptr)
					mConfig.onUartDataRx(mBuf, read_len);
			}
			else
			{
				event.size = 0;
			}
		}
		// Событие ошибки приходит раньше данных, лежавших в это время в FIFO. Поэтому о ней
		// сообщается после паузы на линии: кадр, принятый до помехи целиком, успевает разобраться.
		if ((mRxError != 0) && event.timeout_flag)
		{
			if (((now - mRxError) < RS485_BUSY_MAX_US) && (mConfig.onUartRxError != nullptr))
				mConfig.onUartRxError();
			mRxError = 0;
		}
#if CONFIG_PM_ENABLE
		if (mConfig.blockSleep > 0)
		{
			if (mRS485Timer != nullptr)
				mRS485Timer->start(this, ETimerEvent::SendBack, pdMS_TO_TICKS(mConfig.blockSleep));
			if (!mLock)
			{
				esp_pm_lock_acquire(mPMLock);
				mLock = true;
			}
		}
#endif
		break;
	// События из очереди UART здесь не сбрасываются: каждому из них соответствует запись
	// в наборе очередей, и после сброса набор разошёлся бы с очередью.
	case UART_FIFO_OVF:
		ESP_LOGW(TAG, "CRS485Task: HW FIFO Overflow");
		uart_flush_input(mConfig.port);
		rxError(true);
		break;
	case UART_BUFFER_FULL:
		ESP_LOGW(TAG, "CRS485Task: Ring Buffer Full");
		uart_flush_input(mConfig.port);
		rxError(true);
		break;
	case UART_BREAK:
		ESP_LOGW(TAG, "CRS485Task: Rx Break");
		rxError(false);
		break;
	case UART_PARITY_ERR:
		ESP_LOGW(TAG, "CRS485Task: Parity Error");
		rxError(false);
		break;
	case UART_FRAME_ERR:
		ESP_LOGW(TAG, "CRS485Task: Frame Error");
		rxError(false);
		break;
	case UART_PATTERN_DET:
		break;
	case UART_WAKEUP:
		uart_flush(mConfig.port);
#if CONFIG_PM_ENABLE
		esp_pm_lock_acquire(mPMLock);
		mLock = true;
		if (mConfig.blockSleep > 0)
		{
			if (mRS485Timer != nullptr)
				mRS485Timer->start(this, ETimerEvent::SendBack, pdMS_TO_TICKS(mConfig.blockSleep));
		}
#endif
		break;
	default:
		ESP_LOGW(TAG, "CRS485Task unknown uart event type %d", event.type);
		break;
	}
}

bool CRS485Task::taskMessage()
{
	STaskMessage msg;
	if (!getMessage(&msg))
		return true;

	switch (msg.msgID)
	{
	case MSG_SEND_DATA:
	case MSG_SEND_REPLY:
		if (mConfig.mode != UART_MODE_UART)
		{
			// Линия общая: передача откладывается до тех пор, пока она не освободится, см. transmit().
			std::list<STxItem> &queue = (msg.msgID == MSG_SEND_REPLY) ? mReplies : mEvents;
			if (queue.size() < RS485TASK_LENGTH)
			{
				queue.push_back({msg.msgBody, msg.shortParam, 0, esp_timer_get_time()});
			}
			else
			{
				ESP_LOGW(TAG, "CRS485Task: tx queue full");
				vPortFree(msg.msgBody);
			}
		}
		else
		{
			uart_write_bytes(mConfig.port, msg.msgBody, msg.shortParam);
			vPortFree(msg.msgBody);
			uart_wait_tx_done(mConfig.port, pdMS_TO_TICKS(TASK_MAX_BLOCK_TIME));
		}
		break;
	case MSG_NO_REPLY:
		mBus.onNoReply();
		break;
	case MSG_485_TIMEOUT:
#if CONFIG_PM_ENABLE
		if (mConfig.blockSleep > 0)
		{
			if (mRS485Timer != nullptr)
				mRS485Timer->stop();

			if (mLock)
			{
				esp_pm_lock_release(mPMLock);
				mLock = false;
			}
		}
#endif
		break;
	case MSG_END_TASK:
		return false;
	default:
		ESP_LOGW(TAG, "CRS485Task:unknown message %d", msg.msgID);
		break;
	}
	return true;
}

bool CRS485Task::isLineActive()
{
	uart_dev_t *hw = UART_LL_GET_HW(mConfig.port);
	// Принятое, но ещё не разобранное задачей; байты в FIFO; байт, который принимается сейчас.
	if ((uxQueueMessagesWaiting(m_uart_queue) != 0) || (uart_ll_get_rxfifo_len(hw) != 0))
		return true;
#if CONFIG_IDF_TARGET_ESP32
	return hw->status.st_urx_out != 0;
#else
	return hw->fsm_status.st_urx_out != 0;
#endif
}

TickType_t CRS485Task::transmit()
{
	if (mReplies.empty() && mEvents.empty())
		return TASK_MAX_BLOCK_TIME;

	int64_t now = esp_timer_get_time();
	// Ответ идёт первым. Исключение - сообщение без запроса, просроченное на RS485_HOLD_MAX_US:
	// оно передаётся перед ответом, пока встречная сторона его ждёт и линию не занимает.
	bool reply = !mReplies.empty() && (mEvents.empty() || ((now - mEvents.front().time) < RS485_HOLD_MAX_US));
	std::list<STxItem> &queue = reply ? mReplies : mEvents;

	int64_t wait = mBus.wait(now, isLineActive(), reply, queue.front().time);
	if (wait > 0)
	{
		TickType_t ticks = pdMS_TO_TICKS((wait + 999) / 1000);
		return (ticks > 0) ? ticks : 1;
	}

	STxItem &item = queue.front();
	if (mConfig.mode == UART_MODE_RS485_COLLISION_DETECT)
	{
		// Оборванная коллизией передача оставила у приёмника незавершённый кадр:
		// перед следующим сообщением он закрывается строкой abortMark.
		bool ok = true;
		if (mAborted && (mConfig.abortMark != nullptr))
			ok = sendChecked(mConfig.abortMark, std::strlen(mConfig.abortMark));
		if (ok)
			ok = sendChecked((const char *)item.data, item.size);
		mAborted = !ok;
		if (!ok)
		{
			// Передача наложилась на чужую. Остаток своей и всё принятое за это время искажено:
			// даём ему дойти и выбрасываем, незавершённый кадр верхнего уровня тоже.
			vTaskDelay(pdMS_TO_TICKS(2));
			uart_flush_input(mConfig.port);
			mBus.onCollision(esp_timer_get_time(), RS485_BACKOFF_US + (esp_random() % RS485_BACKOFF_RND_US));
			mRxError = 0;
			if (mConfig.onUartRxError != nullptr)
				mConfig.onUartRxError();
			if (++item.tries < RS485_RETRY_MAX)
				return 0;
			ESP_LOGW(TAG, "CRS485Task: collision, message dropped");
			reply = false;
		}
	}
	else
	{
		uart_write_bytes(mConfig.port, item.data, item.size);
		uart_wait_tx_done(mConfig.port, TASK_MAX_BLOCK_TIME);
	}
	vPortFree(item.data);
	queue.pop_front();
	if (reply)
		mBus.onReplySent(esp_timer_get_time());
	// Следующее сообщение - после разбора накопившихся за время передачи очередей.
	return 0;
}

bool CRS485Task::sendChecked(const char *data, size_t length)
{
	size_t sent = 0;
	bool ok = true;
	// Приёмник включён всегда, и своя передача возвращается с линии. Она должна совпасть
	// с посланным: расхождение или нехватка байтов значат, что одновременно передавал кто-то ещё.
	// Проверка идёт по частям, чтобы длинное сообщение после коллизии не передавалось до конца.
	while (ok && (sent < length))
	{
		size_t size = length - sent;
		if (size > RS485_ECHO_CHUNK)
			size = RS485_ECHO_CHUNK;
		uart_write_bytes(mConfig.port, &data[sent], size);
		size_t got = 0;
		while (ok && (got < size))
		{
			int len = uart_read_bytes(mConfig.port, mBuf, size - got, pdMS_TO_TICKS(RS485_ECHO_TIMEOUT));
			ok = (len > 0) && (std::memcmp(mBuf, &data[sent + got], len) == 0);
			got += (len > 0) ? len : 0;
		}
		sent += size;
	}
	uart_wait_tx_done(mConfig.port, TASK_MAX_BLOCK_TIME);
	return ok;
}

void CRS485Task::run()
{
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
	UBaseType_t m1 = uxTaskGetStackHighWaterMark2(nullptr);
#endif
	STaskMessage msg;
	xQueueAddToSet(mTaskQueue, mQueueSet);
	QueueSetMemberHandle_t xActivatedMember;
	TickType_t wait = TASK_MAX_BLOCK_TIME;

	initUart();

	for (;;)
	{
		xActivatedMember = xQueueSelectFromSet(mQueueSet, wait);
		wdtReset(); // цикл использует набор очередей, а не getMessage
		// Сначала разбирается всё накопленное: решение о передаче принимается по свежему
		// состоянию линии и очередей. На запись набора из очереди берётся ровно одно сообщение.
		while (xActivatedMember != nullptr)
		{
			if (xActivatedMember == m_uart_queue)
			{
				uartEvent();
			}
			else if (!taskMessage())
			{
				goto endTask;
			}
			xActivatedMember = xQueueSelectFromSet(mQueueSet, 0);
		}
		wait = transmit();
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
		UBaseType_t m2 = uxTaskGetStackHighWaterMark2(nullptr);
		if (m2 != m1)
		{
			m1 = m2;
			TDEC("free rs485 stack", m2);
		}
#endif
	}
endTask:
	deinitUart();
	xQueueRemoveFromSet(mTaskQueue, mQueueSet);
	while (getMessage(&msg))
	{
		switch (msg.msgID)
		{
		case MSG_SEND_DATA:
		case MSG_SEND_REPLY:
			vPortFree(msg.msgBody);
			break;
		default:
			break;
		}
	}
	for (auto &item : mReplies)
		vPortFree(item.data);
	mReplies.clear();
	for (auto &item : mEvents)
		vPortFree(item.data);
	mEvents.clear();
}

bool CRS485Task::sendData(char *data, size_t size, TickType_t xTicksToWait, bool reply)
{
	assert(data != nullptr);
	// assert(size < RS485_TX_BUF);

	STaskMessage msg;

	uint8_t *dt = allocNewMsg(&msg, reply ? MSG_SEND_REPLY : MSG_SEND_DATA, size, true);
	std::memcpy(dt, data, size);
	return sendMessage(&msg, xTicksToWait, true);
}

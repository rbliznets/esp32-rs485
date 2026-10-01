/*!
	\file
	\brief Арбитраж полудуплексной линии RS485.
	\authors Близнец Р.А. (r.bliznets@gmail.com)
	\version 1.0.0.0
	\date 01.10.2026
*/

#pragma once

#include <cstdint>

#define RS485_GUARD_US (2000)		///< Тишина на линии перед передачей, мкс.
#define RS485_REPLY_US (100000)		///< Время на ответ после приёма: сообщения без запроса придерживаются, мкс.
#define RS485_TURN_US (30000)		///< Пауза после ответа: время встречной стороне на следующую команду, мкс.
#define RS485_HOLD_MAX_US (300000)	///< Предельная задержка сообщения без запроса, мкс.
#define RS485_BUSY_MAX_US (1000000) ///< Предельное ожидание свободной линии (дольше самого длинного кадра), мкс.
#define RS485_POLL_US (1000)		///< Период опроса занятой линии, мкс.
#define RS485_BACKOFF_US (3000)		///< Пауза перед повтором после коллизии, мкс.
#define RS485_BACKOFF_RND_US (8000) ///< Случайная добавка к паузе перед повтором, мкс.

/// Арбитраж полудуплексной линии: решает, когда можно передавать.
/*!
  Линия общая, и каждая сторона может начать передачу сама. Чтобы передачи не накладывались,
  перед передачей выжидается тишина на линии, а сообщения без запроса придерживаются, пока
  встречная сторона ждёт ответ на свою команду или собирается отправить следующую.
  Времена — в микросекундах от общего начала отсчёта.
*/
class CRS485Bus
{
protected:
	int64_t mLastRx = -RS485_GUARD_US; ///< Время последней активности на приёме.
	int64_t mReplyUntil = 0;		   ///< До этого времени ожидается ответ на принятые данные.
	int64_t mTurnUntil = 0;			   ///< До этого времени линия оставлена встречной стороне.
	int64_t mBusyFrom = -1;			   ///< С какого времени линия занята (-1 — свободна).
	int64_t mBackoffUntil = 0;		   ///< До этого времени передача отложена после коллизии.

public:
	/// Активность на линии без данных (ошибка кадра, помеха).
	inline void onActivity(int64_t now) { mLastRx = now; }

	/// Приняты данные: встречная сторона передаёт команду и будет ждать ответ.
	inline void onRx(int64_t now)
	{
		mLastRx = now;
		mReplyUntil = now + RS485_REPLY_US;
	}

	/// Ответа на принятые данные не будет.
	inline void onNoReply() { mReplyUntil = 0; }

	/// Ответ передан: очередь встречной стороны.
	inline void onReplySent(int64_t now)
	{
		mReplyUntil = 0;
		mTurnUntil = now + RS485_TURN_US;
	}

	/// Передача наложилась на чужую: повтор не раньше чем через backoff.
	inline void onCollision(int64_t now, int64_t backoff)
	{
		mLastRx = now;
		mBackoffUntil = now + backoff;
	}

	/// Можно ли передавать сообщение.
	/*!
	  \param[in] now текущее время.
	  \param[in] active линия занята прямо сейчас (принимается байт или есть неразобранные данные).
	  \param[in] reply true — ответ на команду, false — сообщение без запроса.
	  \param[in] queued время постановки сообщения в очередь.
	  \return 0 — передавать, иначе время до следующей проверки.
	*/
	inline int64_t wait(int64_t now, bool active, bool reply, int64_t queued)
	{
		if (now < mBackoffUntil)
			return mBackoffUntil - now;

		int64_t silence = now - mLastRx;
		if (active || (silence < RS485_GUARD_US))
		{
			if (mBusyFrom < 0)
				mBusyFrom = now;
			// Линия, занятая дольше самого длинного кадра, неисправна: дальше передаём не глядя на неё.
			if ((now - mBusyFrom) >= RS485_BUSY_MAX_US)
				return 0;
			return active ? RS485_POLL_US : (RS485_GUARD_US - silence);
		}
		mBusyFrom = -1;

		if (reply || ((now - queued) >= RS485_HOLD_MAX_US))
			return 0;
		int64_t until = (mReplyUntil > mTurnUntil) ? mReplyUntil : mTurnUntil;
		return (until > now) ? (until - now) : 0;
	}
};

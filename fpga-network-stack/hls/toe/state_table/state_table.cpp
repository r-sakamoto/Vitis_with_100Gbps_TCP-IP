/************************************************
Copyright (c) 2016, Xilinx, Inc.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software
without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.// Copyright (c) 2015 Xilinx, Inc.
************************************************/

#include "state_table.hpp"

using namespace hls;

/** @ingroup state_table
 *  Stores the TCP connection state of each session. It is accessed
 *  from the @ref rx_engine, @ref tx_app_if and from @ref tx_engine.
 *  It also receives Session-IDs from the @ref close_timer, those sessions
 *  are closed and the IDs forwarded to the @ref session_lookup_controller which
 *  releases this ID.
 *  @param[in]		rxEng2stateTable_upd_req
 *  @param[in]		txApp2stateTable_upd_req
 *  @param[in]		txApp2stateTable_req
 *  @param[in]		timer2stateTable_releaseState
 *  @param[out]		stateTable2rxEng_upd_rsp
 *  @param[out]		stateTable2TxApp_upd_rsp
 *  @param[out]		stateTable2txApp_rsp
 *  @param[out]		stateTable2sLookup_releaseSession
 */
void state_table(	stream<stateQuery>&			rxEng2stateTable_upd_req,
					stream<stateQuery>&			txApp2stateTable_upd_req,
					stream<ap_uint<16> >&		txApp2stateTable_req,
					stream<ap_uint<16> >&		timer2stateTable_releaseState,
					stream<sessionState>&		stateTable2rxEng_upd_rsp,
					stream<sessionState>&		stateTable2TxApp_upd_rsp,
					stream<sessionState>&		stateTable2txApp_rsp,
					stream<ap_uint<16> >&		stateTable2sLookup_releaseSession,
					stream<bool>&				stateTable2rxEng_synBacklogFull)
{
#pragma HLS PIPELINE II=1

	static sessionState state_table[MAX_SESSIONS];
	#pragma HLS reset variable=state_table off // NetRV patch 0004: cleared by TOE_CLEAR_AFTER_RESET, not by HLS
	#pragma HLS bind_storage variable=state_table type=RAM_2P impl=BRAM
	#pragma HLS DEPENDENCE variable=state_table inter false

	static ap_uint<16> stt_txSessionID;
	static ap_uint<16> stt_rxSessionID;
	static bool stt_rxSessionLocked = false;
	static bool stt_txSessionLocked = false;

	static stateQuery stt_txAccess;
	static stateQuery stt_rxAccess;
	static bool stt_txWait = false;
	static bool stt_rxWait = false;

	static ap_uint<16> stt_closeSessionID;
	static bool stt_closeWait = false;

	// SYN backlog accounting: number of sessions in SYN_RECEIVED. Every
	// state write compares the previous with the new state. RX writes always
	// follow the locked RX read, whose result is kept; the other writers read
	// the old state here, forwarding the most recent write.
	static ap_uint<16> stt_halfOpen = 0;
	static bool stt_backlogFull = false;
	static sessionState stt_rxOldState = CLOSED;
	static ap_uint<16> stt_lastWrID = 0xFFFF;
	static sessionState stt_lastWrState = CLOSED;
	TOE_CLEAR_AFTER_RESET(stt, MAX_SESSIONS, state_table[clrIdx] = CLOSED;)
	bool wrDone = false;
	ap_uint<16> wrID = 0;
	sessionState wrOld = CLOSED;
	sessionState wrNew = CLOSED;

	ap_uint<16> sessionID = 0;


	// TX App If
	if(!txApp2stateTable_upd_req.empty() && !stt_txWait)
	{
		txApp2stateTable_upd_req.read(stt_txAccess);
		if ((stt_txAccess.sessionID == stt_rxSessionID) && stt_rxSessionLocked) //delay
		{
			stt_txWait = true;
		}
		else
		{
			if (stt_txAccess.write)
			{
				sessionState txOld = state_table[stt_txAccess.sessionID];
				if (stt_txAccess.sessionID == stt_lastWrID)
					txOld = stt_lastWrState;
				wrDone = true; wrID = stt_txAccess.sessionID; wrOld = txOld; wrNew = stt_txAccess.state;
				state_table[stt_txAccess.sessionID] = stt_txAccess.state;
				stt_txSessionLocked = false;
			}
			else
			{
				stateTable2TxApp_upd_rsp.write(state_table[stt_txAccess.sessionID]);
				//lock on every read
				stt_txSessionID = stt_txAccess.sessionID;
				stt_txSessionLocked = true;
			}
		}
	}
	// TX App Stream If
	else if (!txApp2stateTable_req.empty())
	{
		txApp2stateTable_req.read(sessionID);
		stateTable2txApp_rsp.write(state_table[sessionID]);
	}
	// RX Engine
	else if(!rxEng2stateTable_upd_req.empty() && !stt_rxWait)
	{
		rxEng2stateTable_upd_req.read(stt_rxAccess);
		if ((stt_rxAccess.sessionID == stt_txSessionID) && stt_txSessionLocked)
		{
			stt_rxWait = true;
		}
		else
		{
			if (stt_rxAccess.write)
			{
				if (stt_rxAccess.state == CLOSED)// && state_table[stt_rxAccess.sessionID] != CLOSED) // We check if it was not closed before, not sure if necessary
				{
					stateTable2sLookup_releaseSession.write(stt_rxAccess.sessionID);
				}
				wrDone = true; wrID = stt_rxAccess.sessionID; wrOld = stt_rxOldState; wrNew = stt_rxAccess.state;
				state_table[stt_rxAccess.sessionID] = stt_rxAccess.state;
				stt_rxSessionLocked = false;
			}
			else
			{
				sessionState rxCur = state_table[stt_rxAccess.sessionID];
				if (stt_rxAccess.sessionID == stt_lastWrID)
					rxCur = stt_lastWrState;
				stateTable2rxEng_upd_rsp.write(rxCur);
				stt_rxOldState = rxCur;
				stt_rxSessionID = stt_rxAccess.sessionID;
				stt_rxSessionLocked = true;
			}
		}
	}
	// Timer release
	else if (!timer2stateTable_releaseState.empty() && !stt_closeWait) //can only be a close
	{
		timer2stateTable_releaseState.read(stt_closeSessionID);
		// Check if locked
		if (((stt_closeSessionID == stt_rxSessionID) && stt_rxSessionLocked) ||  ((stt_closeSessionID == stt_txSessionID) && stt_txSessionLocked))
		{
			stt_closeWait = true;
		}
		else
		{
			sessionState clOld = state_table[stt_closeSessionID];
			if (stt_closeSessionID == stt_lastWrID)
				clOld = stt_lastWrState;
			wrDone = true; wrID = stt_closeSessionID; wrOld = clOld; wrNew = CLOSED;
			state_table[stt_closeSessionID] = CLOSED;
			stateTable2sLookup_releaseSession.write(stt_closeSessionID);
		}
	}
	else if (stt_txWait)
	{
		if ((stt_txAccess.sessionID != stt_rxSessionID) || !stt_rxSessionLocked)
		{
			if (stt_txAccess.write)
			{
				sessionState txOld = state_table[stt_txAccess.sessionID];
				if (stt_txAccess.sessionID == stt_lastWrID)
					txOld = stt_lastWrState;
				wrDone = true; wrID = stt_txAccess.sessionID; wrOld = txOld; wrNew = stt_txAccess.state;
				state_table[stt_txAccess.sessionID] = stt_txAccess.state;
				stt_txSessionLocked = false;
			}
			else
			{
				stateTable2TxApp_upd_rsp.write(state_table[stt_txAccess.sessionID]);
				stt_txSessionID = stt_txAccess.sessionID;
				stt_txSessionLocked = true;
			}
			stt_txWait = false;
		}
	}
	else if (stt_rxWait)
	{
		if ((stt_rxAccess.sessionID != stt_txSessionID) || !stt_txSessionLocked)
		{
			if (stt_rxAccess.write)
			{
				if (stt_rxAccess.state == CLOSED)
				{
					stateTable2sLookup_releaseSession.write(stt_rxAccess.sessionID);
				}
				wrDone = true; wrID = stt_rxAccess.sessionID; wrOld = stt_rxOldState; wrNew = stt_rxAccess.state;
				state_table[stt_rxAccess.sessionID] = stt_rxAccess.state;
				stt_rxSessionLocked = false;
			}
			else
			{
				sessionState rxCur = state_table[stt_rxAccess.sessionID];
				if (stt_rxAccess.sessionID == stt_lastWrID)
					rxCur = stt_lastWrState;
				stateTable2rxEng_upd_rsp.write(rxCur);
				stt_rxOldState = rxCur;
				stt_rxSessionID = stt_rxAccess.sessionID;
				stt_rxSessionLocked = true;
			}
			stt_rxWait = false;
		}
	}
	else if (stt_closeWait)
	{
		if (((stt_closeSessionID != stt_rxSessionID) || !stt_rxSessionLocked) && ((stt_closeSessionID != stt_txSessionID) || !stt_txSessionLocked))
		{
			sessionState clOld = state_table[stt_closeSessionID];
			if (stt_closeSessionID == stt_lastWrID)
				clOld = stt_lastWrState;
			wrDone = true; wrID = stt_closeSessionID; wrOld = clOld; wrNew = CLOSED;
			state_table[stt_closeSessionID] = CLOSED;
			stateTable2sLookup_releaseSession.write(stt_closeSessionID);
			stt_closeWait = false;
		}
	}
	if (wrDone)
	{
		if (wrNew == SYN_RECEIVED && wrOld != SYN_RECEIVED)
		{
			stt_halfOpen++;
		}
		else if (wrOld == SYN_RECEIVED && wrNew != SYN_RECEIVED && stt_halfOpen != 0)
		{
			stt_halfOpen--;
		}
		stt_lastWrID = wrID;
		stt_lastWrState = wrNew;
	}
	// publish changes of the backlog-full condition to the RX engine
	bool backlogFull = (stt_halfOpen >= SYN_BACKLOG_MAX);
	if (backlogFull != stt_backlogFull && !stateTable2rxEng_synBacklogFull.full())
	{
		stateTable2rxEng_synBacklogFull.write(backlogFull);
		stt_backlogFull = backlogFull;
	}
}


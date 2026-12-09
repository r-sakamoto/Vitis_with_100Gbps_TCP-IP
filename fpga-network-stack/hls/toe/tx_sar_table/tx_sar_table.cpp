/*
 * Copyright (c) 2019, Systems Group, ETH Zurich
 * Copyright (c) 2016, Xilinx, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "tx_sar_table.hpp"

using namespace hls;

/** @ingroup tx_sar_table
 *  This data structure stores the TX(transmitting) sliding window
 *  and handles concurrent access from the @ref rx_engine, @ref tx_app_if
 *  and @ref tx_engine
 *  @TODO check if locking is actually required, especially for rxOut
 *  @param[in] rxEng2txSar_upd_req
 *  @param[in] txEng2txSar_upd_req
 *  @param[in] txApp2txSar_app_push
 *  @param[out] txSar2rxEng_upd_rsp
 *  @param[out] txSar2txEng_upd_rsp
 *  @param[out] txSar2txApp_ack_push
 */
void tx_sar_table(	stream<rxTxSarQuery>&			rxEng2txSar_upd_req,
					stream<txTxSarQuery>&			txEng2txSar_upd_req,
					stream<txAppTxSarPush>&			txApp2txSar_app_push,
					stream<rxTxSarReply>&			txSar2rxEng_upd_rsp,
					stream<txTxSarReply>&			txSar2txEng_upd_rsp,
					stream<txSarAckPush>&			txSar2txApp_ack_push)
{
#pragma HLS PIPELINE II=1

	static txSarEntry tx_table[MAX_SESSIONS];
	#pragma HLS reset variable=tx_table off // NetRV patch 0004: cleared by TOE_CLEAR_AFTER_RESET, not by HLS
	// free-running clock for the idle-restart check (units of 1024 cycles)
	static ap_uint<48> tst_clock = 0;
	tst_clock++;
	ap_uint<32> nowUnits = tst_clock(41, CWND_IDLE_UNIT_SHIFT);
	#pragma HLS DEPENDENCE variable=tx_table inter false
	#pragma HLS bind_storage variable=tx_table type=RAM_T2P impl=BRAM
	TOE_CLEAR_AFTER_RESET(txs, MAX_SESSIONS, tx_table[clrIdx] = txSarEntry();)

	// TX Engine
	if (!txEng2txSar_upd_req.empty())
	{
		txTxSarQuery tst_txEngUpdate = txEng2txSar_upd_req.read();
		if (tst_txEngUpdate.write)
		{
			if (tst_txEngUpdate.rtHighWrite)
			{
				tx_table[tst_txEngUpdate.sessionID].rtHigh = tst_txEngUpdate.not_ackd;
			}
			else if (!tst_txEngUpdate.isRtQuery)
			{
				tx_table[tst_txEngUpdate.sessionID].not_ackd = tst_txEngUpdate.not_ackd;
				tx_table[tst_txEngUpdate.sessionID].lastTxTime = nowUnits;
				if (tst_txEngUpdate.cwrClear)
				{
					tx_table[tst_txEngUpdate.sessionID].cwrPending = false;
				}
				if (tst_txEngUpdate.init)
				{
					tx_table[tst_txEngUpdate.sessionID].app = tst_txEngUpdate.not_ackd;
					tx_table[tst_txEngUpdate.sessionID].ackd = tst_txEngUpdate.not_ackd-1;
					// cong_window/slowstart_threshold are initialized by the
					// rx-side init, which carries the session MSS
					tx_table[tst_txEngUpdate.sessionID].finReady = tst_txEngUpdate.finReady;
					tx_table[tst_txEngUpdate.sessionID].finSent = tst_txEngUpdate.finSent;
					// Init ACK to txAppInterface
#if !(TCP_NODELAY)
					txSar2txApp_ack_push.write(txSarAckPush(tst_txEngUpdate.sessionID, tst_txEngUpdate.not_ackd, 1));
#else
					txSar2txApp_ack_push.write(txSarAckPush(tst_txEngUpdate.sessionID, tst_txEngUpdate.not_ackd, 0x3908 /* 10 x 1460(MSS) */, 1));
#endif
				}
				if (tst_txEngUpdate.finReady)
				{
					tx_table[tst_txEngUpdate.sessionID].finReady = tst_txEngUpdate.finReady;
				}
				if (tst_txEngUpdate.finSent)
				{
					tx_table[tst_txEngUpdate.sessionID].finSent = tst_txEngUpdate.finSent;
				}
			}
			else
			{
				txTxSarRtQuery txEngRtUpdate = tst_txEngUpdate;
				tx_table[tst_txEngUpdate.sessionID].slowstart_threshold = txEngRtUpdate.getThreshold();
				// RFC 5681: after an RTO the loss window is one full-sized segment
				ap_uint<16> lwMss = tx_table[tst_txEngUpdate.sessionID].mss;
				tx_table[tst_txEngUpdate.sessionID].cong_window = (lwMss == 0) ? (ap_uint<16>)MSS : lwMss;
				tx_table[tst_txEngUpdate.sessionID].ca_acc = 0;
				// a timeout ends the fast recovery and any pending D-SACK undo
				tx_table[tst_txEngUpdate.sessionID].undoValid = false;
				// The timeout retransmits only the first unacked segment. Enter
				// NewReno loss recovery up to snd_nxt (RFC 6582 / RFC 5681 go-back
				// after RTO): every partial ACK then triggers the next retransmit
				// burst from the new snd_una (rx engine partialRt, rtHigh =
				// snd_una). Without it the remaining holes were resent one
				// segment per RTO, as snd_nxt was already past them.
				tx_table[tst_txEngUpdate.sessionID].fastRetransmitted = true;
				tx_table[tst_txEngUpdate.sessionID].recoverSeq = tx_table[tst_txEngUpdate.sessionID].not_ackd;
				tx_table[tst_txEngUpdate.sessionID].rtHigh = tx_table[tst_txEngUpdate.sessionID].ackd;
				tx_table[tst_txEngUpdate.sessionID].count = 0;
			}
		}
		else // Read
		{
			txSarEntry entry = tx_table[tst_txEngUpdate.sessionID];
			// idle restart (RFC 5681 4.1): if the connection sent nothing for
			// ~1s and has nothing outstanding, restart from the initial window
			// so a long-idle session does not burst a full stale cwnd.
			// (With TCP_NODELAY the very first admission after idle may still
			// use the stale app-side min_window; from this read on, growth
			// restarts from IW in slow start.)
			if (entry.not_ackd == entry.ackd
					&& (ap_uint<32>)(nowUnits - entry.lastTxTime) > (ap_uint<32>)CWND_IDLE_THRESHOLD)
			{
				ap_uint<16> rwMss = (entry.mss == 0) ? (ap_uint<16>)MSS : entry.mss;
				ap_uint<WINDOW_BITS> iw = 10 * rwMss;
				ap_uint<WINDOW_BITS> iwCap = (2 * rwMss > 14600) ? (ap_uint<WINDOW_BITS>)(2 * rwMss) : (ap_uint<WINDOW_BITS>)14600;
				ap_uint<WINDOW_BITS> rw = (iw > iwCap) ? iwCap : iw;
				if (entry.cong_window > rw)
				{
					entry.cong_window = rw;
					tx_table[tst_txEngUpdate.sessionID].cong_window = rw;
					tx_table[tst_txEngUpdate.sessionID].ca_acc = 0;
				}
			}
			//Pre-calculated usedLength, minWindow to improve timing in metaLoader
			//When calculating the usedLength we also consider if the FIN was already sent
			ap_uint<WINDOW_BITS> usedLength = ((ap_uint<WINDOW_BITS>) entry.not_ackd - entry.ackd);
			ap_uint<WINDOW_BITS> usedLengthWithFIN = ((ap_uint<WINDOW_BITS>) entry.not_ackd - entry.ackd);
			if (entry.finSent)
			{
				usedLengthWithFIN--;
			}
			ap_uint<WINDOW_BITS> minWindow = 0;
#if !(WINDOW_SCALE)
			if (entry.cong_window < entry.recv_window)
			{
				minWindow = entry.cong_window;
			}
			else
			{
				minWindow = entry.recv_window;
			}
#else
			ap_uint<4> win_shift = entry.win_shift;
			ap_uint<30> scaled_recv_window = 0;
			scaled_recv_window(win_shift+15, win_shift) = entry.recv_window;
			if (entry.cong_window < scaled_recv_window)
			{
				minWindow = entry.cong_window;
			}
			else
			{
				minWindow = scaled_recv_window;
			}
#endif
			ap_uint<WINDOW_BITS> usableWindow = 0;
			// was inverted (minWindow < usedLength), yielding 0 whenever window
			// was actually available and an underflowed value when oversubscribed
			if (minWindow > usedLength)
			{
				usableWindow = minWindow - usedLength;
			}
			txTxSarReply txEngReply(	entry.ackd,
										entry.not_ackd,
										usableWindow, //minWindow,
										entry.app,
										usedLength,
										entry.finReady,
										entry.finSent);
			txEngReply.mss = entry.mss;
			txEngReply.peerSackStart = entry.peerSackStart;
			txEngReply.peerSackEnd = entry.peerSackEnd;
			txEngReply.peerSackValid = entry.peerSackValid;
			txEngReply.peerSackStart2 = entry.peerSackStart2;
			txEngReply.peerSackEnd2 = entry.peerSackEnd2;
			txEngReply.peerSackValid2 = entry.peerSackValid2;
			txEngReply.ecnEnabled = entry.ecnEnabled;
			txEngReply.cwrPending = entry.cwrPending;
			txSar2txEng_upd_rsp.write(txEngReply);
		}
	}
	// TX App Stream If
	else if (!txApp2txSar_app_push.empty()) //write only
	{
	 	txAppTxSarPush push = txApp2txSar_app_push.read();
		tx_table[push.sessionID].app = push.app;
	}
	// RX Engine
	else if (!rxEng2txSar_upd_req.empty())
	{
		rxTxSarQuery tst_rxEngUpdate = rxEng2txSar_upd_req.read();
		if (tst_rxEngUpdate.write)
		{
			tx_table[tst_rxEngUpdate.sessionID].ackd = tst_rxEngUpdate.ackd;
			tx_table[tst_rxEngUpdate.sessionID].recv_window = tst_rxEngUpdate.recv_window;
			tx_table[tst_rxEngUpdate.sessionID].cong_window = tst_rxEngUpdate.cong_window;
			tx_table[tst_rxEngUpdate.sessionID].ca_acc = tst_rxEngUpdate.ca_acc;
			tx_table[tst_rxEngUpdate.sessionID].count = tst_rxEngUpdate.count;
			tx_table[tst_rxEngUpdate.sessionID].fastRetransmitted = tst_rxEngUpdate.fastRetransmitted;
			tx_table[tst_rxEngUpdate.sessionID].peerSackStart = tst_rxEngUpdate.peerSackStart;
			tx_table[tst_rxEngUpdate.sessionID].peerSackEnd = tst_rxEngUpdate.peerSackEnd;
			tx_table[tst_rxEngUpdate.sessionID].peerSackValid = tst_rxEngUpdate.peerSackValid;
			tx_table[tst_rxEngUpdate.sessionID].peerSackStart2 = tst_rxEngUpdate.peerSackStart2;
			tx_table[tst_rxEngUpdate.sessionID].peerSackEnd2 = tst_rxEngUpdate.peerSackEnd2;
			tx_table[tst_rxEngUpdate.sessionID].peerSackValid2 = tst_rxEngUpdate.peerSackValid2;
			if (tst_rxEngUpdate.init)
			{
				tx_table[tst_rxEngUpdate.sessionID].ecnEnabled = tst_rxEngUpdate.ecnEnabled;
				tx_table[tst_rxEngUpdate.sessionID].cwrPending = false;
				tx_table[tst_rxEngUpdate.sessionID].ecnHold = false;
				tx_table[tst_rxEngUpdate.sessionID].undoValid = false;
			}
			else if (tst_rxEngUpdate.ecnUpdate)
			{
				tx_table[tst_rxEngUpdate.sessionID].ecnHold = tst_rxEngUpdate.ecnHold;
				if (tst_rxEngUpdate.ecnReduce)
				{
					tx_table[tst_rxEngUpdate.sessionID].cwrPending = true;
					tx_table[tst_rxEngUpdate.sessionID].ecnRecover = tst_rxEngUpdate.ecnRecover;
				}
			}
			if (tst_rxEngUpdate.undoUpdate)
			{
				tx_table[tst_rxEngUpdate.sessionID].undoValid = tst_rxEngUpdate.undoValid;
				tx_table[tst_rxEngUpdate.sessionID].undoCwnd = tst_rxEngUpdate.undoCwnd;
				tx_table[tst_rxEngUpdate.sessionID].undoSsthresh = tst_rxEngUpdate.undoSsthresh;
				tx_table[tst_rxEngUpdate.sessionID].undoSeq = tst_rxEngUpdate.undoSeq;
			}
			if (tst_rxEngUpdate.recoverWrite)
			{
				tx_table[tst_rxEngUpdate.sessionID].recoverSeq = tst_rxEngUpdate.recoverSeq;
				tx_table[tst_rxEngUpdate.sessionID].rtHigh = tst_rxEngUpdate.rtHigh;
			}
			// effective cwnd for the app-side min_window push (on init the
			// query still carries a stale value, use the fresh IW instead)
			ap_uint<WINDOW_BITS> effCongWindow = tst_rxEngUpdate.cong_window;
#if (WINDOW_SCALE)
			ap_uint<4> win_shift = 0;
			if (tst_rxEngUpdate.writeSsthresh)
			{
				// entering fast recovery (RFC 5681): rx engine computed the new threshold
				tx_table[tst_rxEngUpdate.sessionID].slowstart_threshold = tst_rxEngUpdate.ssthresh;
			}
			if (tst_rxEngUpdate.init)
			{
				win_shift = tst_rxEngUpdate.win_shift;
				tx_table[tst_rxEngUpdate.sessionID].win_shift = tst_rxEngUpdate.win_shift;
				tx_table[tst_rxEngUpdate.sessionID].mss = tst_rxEngUpdate.mss;
				// RFC 6928 initial window: min(10*MSS, max(2*MSS, 14600))
				ap_uint<WINDOW_BITS> iw = 10 * tst_rxEngUpdate.mss;
				ap_uint<WINDOW_BITS> iwCap = (2 * tst_rxEngUpdate.mss > 14600) ? (ap_uint<WINDOW_BITS>)(2 * tst_rxEngUpdate.mss) : (ap_uint<WINDOW_BITS>)14600;
				effCongWindow = (iw > iwCap) ? iwCap : iw;
				tx_table[tst_rxEngUpdate.sessionID].cong_window = effCongWindow;
				tx_table[tst_rxEngUpdate.sessionID].slowstart_threshold = CONGESTION_WINDOW_MAX;
				tx_table[tst_rxEngUpdate.sessionID].ca_acc = 0;
			}
			else
			{
				win_shift = tx_table[tst_rxEngUpdate.sessionID].win_shift;
			}
#endif
			// Push ACK to txAppInterface
#if !(TCP_NODELAY)
			txSar2txApp_ack_push.write(txSarAckPush(tst_rxEngUpdate.sessionID, tst_rxEngUpdate.ackd));
#else

#if (WINDOW_SCALE)
			ap_uint<30> scaled_recv_window = 0;
			scaled_recv_window(win_shift+15, win_shift) = tst_rxEngUpdate.recv_window;
#else
			ap_uint<30> scaled_recv_window = tst_rxEngUpdate.recv_window;
#endif
			ap_uint<WINDOW_BITS> minWindow = 0;
			if (effCongWindow < scaled_recv_window) //tst_rxEngUpdate.recv_window)
			{
				minWindow = effCongWindow;
			}
			else
			{
				minWindow = scaled_recv_window;
			}
			txSar2txApp_ack_push.write(txSarAckPush(tst_rxEngUpdate.sessionID, tst_rxEngUpdate.ackd, minWindow));
#endif
		}
		else
		{
			rxTxSarReply rxEngReply(	tx_table[tst_rxEngUpdate.sessionID].ackd,
													tx_table[tst_rxEngUpdate.sessionID].not_ackd,
													tx_table[tst_rxEngUpdate.sessionID].cong_window,
													tx_table[tst_rxEngUpdate.sessionID].slowstart_threshold,
													tx_table[tst_rxEngUpdate.sessionID].count,
													tx_table[tst_rxEngUpdate.sessionID].fastRetransmitted);
			rxEngReply.mss = tx_table[tst_rxEngUpdate.sessionID].mss;
			rxEngReply.ca_acc = tx_table[tst_rxEngUpdate.sessionID].ca_acc;
			rxEngReply.recv_window = tx_table[tst_rxEngUpdate.sessionID].recv_window;
			rxEngReply.peerSackStart = tx_table[tst_rxEngUpdate.sessionID].peerSackStart;
			rxEngReply.peerSackEnd = tx_table[tst_rxEngUpdate.sessionID].peerSackEnd;
			rxEngReply.peerSackValid = tx_table[tst_rxEngUpdate.sessionID].peerSackValid;
			rxEngReply.peerSackStart2 = tx_table[tst_rxEngUpdate.sessionID].peerSackStart2;
			rxEngReply.peerSackEnd2 = tx_table[tst_rxEngUpdate.sessionID].peerSackEnd2;
			rxEngReply.peerSackValid2 = tx_table[tst_rxEngUpdate.sessionID].peerSackValid2;
			rxEngReply.ecnEnabled = tx_table[tst_rxEngUpdate.sessionID].ecnEnabled;
			rxEngReply.ecnHold = tx_table[tst_rxEngUpdate.sessionID].ecnHold;
			rxEngReply.ecnRecover = tx_table[tst_rxEngUpdate.sessionID].ecnRecover;
			rxEngReply.undoValid = tx_table[tst_rxEngUpdate.sessionID].undoValid;
			rxEngReply.undoCwnd = tx_table[tst_rxEngUpdate.sessionID].undoCwnd;
			rxEngReply.undoSsthresh = tx_table[tst_rxEngUpdate.sessionID].undoSsthresh;
			rxEngReply.undoSeq = tx_table[tst_rxEngUpdate.sessionID].undoSeq;
			rxEngReply.recoverSeq = tx_table[tst_rxEngUpdate.sessionID].recoverSeq;
			rxEngReply.rtHigh = tx_table[tst_rxEngUpdate.sessionID].rtHigh;
			txSar2rxEng_upd_rsp.write(rxEngReply);
		}
	}
}

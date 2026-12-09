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

#include "toe_config.hpp"
#include "tx_engine.hpp"
#include "../../ipv4/ipv4.hpp"
#include "../two_complement_subchecksums.hpp"


/** @ingroup tx_engine
 *  @name metaLoader
 *  The metaLoader reads the Events from the EventEngine then it loads all the necessary MetaData from the data
 *  structures (RX & TX Sar Table). Depending on the Event type it generates the necessary MetaData for the
 *  ipHeaderConstruction and the pseudoHeaderConstruction.
 *  Additionally it requests the IP Tuples from the Session. In some special cases the IP Tuple is delivered directly
 *  from @ref rx_engine and does not have to be loaded from the Session Table. The isLookUpFifo indicates this special cases.
 *  Lookup Table for the current session.
 *  Depending on the Event Type the retransmit or/and probe Timer is set.
 *  @param[in]		eventEng2txEng_event
 *  @param[in]		rxSar2txEng_upd_rsp
 *  @param[in]		txSar2txEng_upd_rsp
 *  @param[out]		txEng2rxSar_upd_req
 *  @param[out]		txEng2txSar_upd_req
 *  @param[out]		txEng2timer_setRetransmitTimer
 *  @param[out]		txEng2timer_setProbeTimer
 *  @param[out]		txEng_ipMetaFifoOut
 *  @param[out]		txEng_tcpMetaFifoOut
 *  @param[out]		txBufferReadCmd
 *  @param[out]		txEng2sLookup_rev_req
 *  @param[out]		txEng_isLookUpFifoOut
 *  @param[out]		txEng_tupleShortCutFifoOut
 */
void metaLoader(hls::stream<extendedEvent>&				eventEng2txEng_event,
				hls::stream<rxSarReply>&				rxSar2txEng_rsp,
				hls::stream<txTxSarReply>&				txSar2txEng_upd_rsp,
				hls::stream<ap_uint<17> >&				txEng2rxSar_req,
				hls::stream<txTxSarQuery>&				txEng2txSar_upd_req,
				hls::stream<txRetransmitTimerSet>&		txEng2timer_setRetransmitTimer,
				hls::stream<ap_uint<16> >&				txEng2timer_setProbeTimer,
				hls::stream<ap_uint<17> >&				txEng_ipMetaFifoOut, //[15:0] TCP length - 20, [16] ECT
				hls::stream<tx_engine_meta>&			txEng_tcpMetaFifoOut,
				hls::stream<mmCmd>&						txBufferReadCmd,
				hls::stream<ap_uint<16> >&				txEng2sLookup_rev_req,
				hls::stream<bool>&						txEng_isLookUpFifoOut,
#if (TCP_NODELAY)
				hls::stream<ap_uint<2> >&				txEng_isDDRbypass, //0=from mem, 1=bypass, 2=discard dup then mem
				hls::stream<ap_uint<16> >&				txApp2txEng_wrDone, // NetRV patch 0003
#endif
				hls::stream<fourTuple>&					txEng_tupleShortCutFifoOut,
				hls::stream<ap_uint<1> >&				readCountFifo,
				hls::stream<rttEvent>&					txEng2rtt_event)
{
#pragma HLS INLINE off
#pragma HLS pipeline II=1

	static ap_uint<2> ml_FsmState = 0; //0=idle, 1=load/handle event, 2=RT loop
	static bool ml_sarLoaded = false;
	static extendedEvent ml_curEvent;
	static ap_uint<32> ml_randomValue= 0x562301af;
	// free-running counter mixed into the ISN (RFC 6528 direction: a
	// monotonic time component so ISNs are not a pure LFSR sequence)
	static ap_uint<32> isnClock = 0;

	static ap_uint<2> ml_segmentCount = 0;
	static ap_uint<16> ml_segOffset = 0; //progress within an oversized app write (TX segmentation)
	static rxSarReply	rxSar;
	static txTxSarReply	txSarReg;
	// RT loop state (offsets relative to snd_una at load time)
	static ap_uint<32> ml_rtSeq;
	static ap_uint<WINDOW_BITS+1> ml_rtPos;
	static ap_uint<WINDOW_BITS+1> ml_rtFlight;
	static ap_uint<16> ml_rtMss;
	static ap_uint<WINDOW_BITS+1> ml_rtStart1, ml_rtEnd1, ml_rtStart2, ml_rtEnd2;
	static bool ml_rtSkip1, ml_rtSkip2, ml_rtClamp1, ml_rtClamp2;
	ap_uint<WINDOW_BITS> slowstart_threshold = 0;
	static tx_engine_meta meta;
	rstEvent resetEvent;
#if (TCP_NODELAY)
	// NetRV patch 0003: an app write larger than the session MSS is read back
	// from the TX buffer. The read command of its first segment is held until
	// tx_app_interface reports that the write of this app write (wrSeq) has
	// completed (DataMover status); before, the read could overtake the write
	// and send stale buffer contents. Only the read command waits: the first
	// segment's metadata (code 2) is already out, so read_data_arbiter discards
	// the duplicate bypass packet and the write to memory can complete.
	static ap_uint<16> ml_wrDone = 0;
	static bool ml_rdHold = false;
	static mmCmd ml_rdHoldCmd;
	static ap_uint<16> ml_rdHoldSeq;
	if (!txApp2txEng_wrDone.empty())
	{
		ml_wrDone = txApp2txEng_wrDone.read();
	}
#endif

	isnClock++;

#if (TCP_NODELAY)
	if (ml_rdHold)
	{
		ap_uint<16> ahead = ml_wrDone - ml_rdHoldSeq;
		if (ahead[15] == 0)
		{
			txBufferReadCmd.write(ml_rdHoldCmd);
			ml_rdHold = false;
		}
	}
	else
#endif
	switch (ml_FsmState)
	{
	case 0:
		if (!eventEng2txEng_event.empty())
		{
			eventEng2txEng_event.read(ml_curEvent);
			readCountFifo.write(1);
			ml_sarLoaded = false;
			//NOT necessary for SYN/SYN_ACK only needs one
			switch (ml_curEvent.type)
			{
			case RT:
				txEng2rxSar_req.write(ml_curEvent.sessionID);
				txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				break;
			case TX:
				txEng2rxSar_req.write(ml_curEvent.sessionID);
				txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				break;
			case SYN_ACK:
				txEng2rxSar_req.write(ml_curEvent.sessionID);
				txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				break;
			case FIN:
				txEng2rxSar_req.write(ml_curEvent.sessionID);
				txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				break;
			case RST:
				// Get txSar for SEQ numb
				resetEvent = ml_curEvent;
				if (resetEvent.hasSessionID())
				{
					txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				}
				break;
			case ACK_NODELAY:
			case ACK:
			case KEEPALIVE:
				// an ACK reports (and so consumes) a pending D-SACK block
				txEng2rxSar_req.write((ap_uint<17>)ml_curEvent.sessionID | ((ap_uint<17>)(ml_curEvent.type != KEEPALIVE) << 16));
				txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				break;
			case SYN:
				if (ml_curEvent.rt_count != 0)
				{
					txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID));
				}
				break;
			default:
				break;
			}
			ml_FsmState = 1;
			ml_randomValue++; //make sure it doesn't become zero TODO move this out of if, but breaks my testsuite
		} //if not empty
		ml_segmentCount = 0;
		break;
	case 1:
		switch(ml_curEvent.type)
		{
		// When Nagle's algorithm disabled
		// Can bypass DDR
#if (TCP_NODELAY)
		case TX:
			if ((!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty()) || ml_sarLoaded)
			{
				txTxSarReply txSar;
				if (!ml_sarLoaded)
				{
					rxSar2txEng_rsp.read(rxSar);
					txSar = txSar2txEng_upd_rsp.read();
					ml_segOffset = 0;
				}
				else
				{
					txSar = txSarReg;
				}
				// per-session effective MSS (min(peer MSS, local MSS));
				// the 12B timestamps option eats into the payload budget
				ap_uint<16> sessionMSS = (txSar.mss == 0) ? (ap_uint<16>)MSS : txSar.mss;
				if (rxSar.tsEnabled)
				{
					sessionMSS -= 12;
				}

				meta.ackNumb = rxSar.recvd;
				meta.seqNumb = txSar.not_ackd + ml_segOffset;
				meta.window_size = rxSar.windowSize; //Precalcualted in rx_sar_table ((rxSar.appd - rxSar.recvd) - 1)
				meta.ack = 1; // ACK is always set when established
				meta.rst = 0;
				meta.syn = 0;
				meta.fin = 0;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				// ECN: echo a pending CE mark; the first new data segment
				// after a cwnd reduction carries CWR (RFC 3168 6.1.2)
				meta.ece = rxSar.ecePending;
				meta.cwr = ml_sarLoaded ? false : txSar.cwrPending;
				ap_uint<17> ipMetaEct = 0;
				ipMetaEct[16] = txSar.ecnEnabled;
				txTxSarQuery sndUpd(ml_curEvent.sessionID, txSar.not_ackd + ml_curEvent.length, 1);
				sndUpd.cwrClear = meta.cwr;

				if (ml_curEvent.length <= sessionMSS)
				{
					// single segment: payload comes from the DDR-bypass
					// duplicate stream (original fast path)
					meta.length = ml_curEvent.length;
					// PSH only when the segment ends in a new 64KB block of the
					// sequence space (like the last segment of a 64KB TSO burst).
					// Each app write is one segment here, so PSH on every one
					// made the Linux receiver flush GRO per packet: a single
					// flow was bound by one core at ~4.5 Gbit/s.
					meta.psh = ((txSar.not_ackd + ml_curEvent.length) >> 16) != (txSar.not_ackd >> 16);

					//this is hack, makes sure that probeTimer is never set.
					//ProbeTimer is not used, since application checks space before transmitting
					if (0x7FFF < ml_curEvent.length) // Ox7FFF = 32767
					{
						txEng2timer_setProbeTimer.write(ml_curEvent.sessionID);
					}

					txEng2txSar_upd_req.write(sndUpd);
					//This state is always left
					ml_FsmState = 0;

					// Send a packet only if there is data or we want to send an empty probing message
					if (meta.length != 0)
					{
						txEng_ipMetaFifoOut.write(ipMetaEct | (meta.length + (meta.ts ? 12 : 0)));
						txEng_tcpMetaFifoOut.write(meta);
						txEng_isLookUpFifoOut.write(true);
						txEng_isDDRbypass.write(1);
						txEng2sLookup_rev_req.write(ml_curEvent.sessionID);

						// Only set RT timer if we actually send sth
						txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID));
						// RTT sample: measurement completes when this data is ACKed
						txEng2rtt_event.write(rttEvent(ml_curEvent.sessionID, txSar.not_ackd + ml_curEvent.length, 0));
					}
				}
				else
				{
					// app write larger than the session MSS: segment it. The
					// payload was also written into the TX buffer (for
					// retransmission), so read it back from DDR in MSS-sized
					// chunks. The duplicate bypass-stream packet is discarded
					// by read_data_arbiter (code 2 on the first segment).
					ap_uint<16> remaining = ml_curEvent.length - ml_segOffset;
					meta.length = (remaining > sessionMSS) ? sessionMSS : remaining;
					meta.psh = (remaining <= sessionMSS);

					ap_uint<32> pkgAddr = 0;
					pkgAddr(31, 30) = 0x00;
					pkgAddr(29, WINDOW_BITS) = ml_curEvent.sessionID(13, 0);
					pkgAddr(WINDOW_BITS-1, 0) = ml_curEvent.address + ml_segOffset;

					if (ml_segOffset == 0)
					{
						txEng2txSar_upd_req.write(sndUpd);
						// RTT sample: measurement completes when the whole write is ACKed
						txEng2rtt_event.write(rttEvent(ml_curEvent.sessionID, txSar.not_ackd + ml_curEvent.length, 0));
					}

					if (ml_segOffset == 0)
					{
						// NetRV patch 0003: wait for the write (see above)
						ml_rdHoldCmd = mmCmd(pkgAddr, meta.length);
						ml_rdHoldSeq = ml_curEvent.wrSeq;
						ml_rdHold = true;
					}
					else
					{
						txBufferReadCmd.write(mmCmd(pkgAddr, meta.length));
					}
					txEng_ipMetaFifoOut.write(ipMetaEct | (meta.length + (meta.ts ? 12 : 0)));
					txEng_tcpMetaFifoOut.write(meta);
					txEng_isLookUpFifoOut.write(true);
					txEng_isDDRbypass.write((ml_segOffset == 0) ? (ap_uint<2>)2 : (ap_uint<2>)0);
					txEng2sLookup_rev_req.write(ml_curEvent.sessionID);
					txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID));

					ml_segOffset += meta.length;
					if (ml_segOffset == ml_curEvent.length)
					{
						ml_FsmState = 0;
					}
				}
				ml_sarLoaded = true;
				txSarReg = txSar;

				#ifndef __SYNTHESIS__
				std::cout<<"TX";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<meta.seqNumb;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<meta.length<<std::endl;
				#endif
			}

			break;
#else
		case TX:
			// Sends everyting between txSar.not_ackd and txSar.app
			if ((!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty()) || ml_sarLoaded)
			{
				txTxSarReply txSar;
				ap_uint<WINDOW_BITS> currLength = 0;
				if (!ml_sarLoaded)
				{
					rxSar2txEng_rsp.read(rxSar);
					txSar2txEng_upd_rsp.read(txSar);
				}
				else
				{
					txSar = txSarReg;
				}
				// per-session effective MSS (min(peer MSS, local MSS));
				// the 12B timestamps option eats into the payload budget
				ap_uint<16> sessionMSS = (txSar.mss == 0) ? (ap_uint<16>)MSS : txSar.mss;
				if (rxSar.tsEnabled)
				{
					sessionMSS -= 12;
				}

				//Compute our space, Advertise at least a quarter/half, otherwise 0
				meta.ackNumb = rxSar.recvd;
				meta.seqNumb = txSar.not_ackd;
				meta.window_size = rxSar.windowSize; //Precalcualted in rx_sar_table ((rxSar.appd - rxSar.recvd) - 1)
				meta.ack = 1; // ACK is always set when established
				meta.rst = 0;
				meta.syn = 0;
				meta.fin = 0;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				meta.length = 0;
				// ECN (see the TCP_NODELAY path)
				meta.ece = rxSar.ecePending;
				meta.cwr = ml_sarLoaded ? false : txSar.cwrPending;
				ap_uint<17> ipMetaEct = 0;
				ipMetaEct[16] = txSar.ecnEnabled;

				currLength = (txSar.app - ((ap_uint<WINDOW_BITS>)txSar.not_ackd));
				// Construct address before modifying txSar.not_ackd
				ap_uint<32> pkgAddr = 0;

				//pkgAddr(31, 30) = 0x01;
				pkgAddr(31, 30) = 0x00; //TODO: this is combined with addr offset calculation in mem_inf to separate rx and tx
				pkgAddr(29, WINDOW_BITS) = ml_curEvent.sessionID(13, 0);
				pkgAddr(WINDOW_BITS-1, 0) = txSar.not_ackd(WINDOW_BITS-1, 0); //ml_curEvent.address;


				// Check length, if bigger than Usable Window or MMS
				//precomputed in txSar Table: usableWindow = (min(recv_window, cong_windwo) < usedLength ? (min(recv_window, cong_window) - usedLength) : 0)
				if (currLength <= txSar.usableWindow)
				{
					if (currLength >= sessionMSS) //TODO use maxSegmentCount
					{
						// We stay in this state and sent immediately another packet
						txSar.not_ackd += sessionMSS;
						meta.length = sessionMSS;
						meta.psh = (currLength == sessionMSS);
					}
					else
					{
						meta.psh = 1;
						// If we sent all data, there might be a fin we have to sent too
						if (txSar.finReady && (txSar.ackd == txSar.not_ackd || currLength == 0))
						{
							ml_curEvent.type = FIN;
						}
						else
						{
							ml_FsmState = 0;
						}
						// Check if small segment and if unacknowledged data in pipe (Nagle)
//#if !(TCP_NODELAY)
						if (txSar.ackd == txSar.not_ackd)
//#endif
						{
							txSar.not_ackd += currLength;
							meta.length = currLength;
						}
//#if !(TCP_NODELAY)
						else
						{
							txEng2timer_setProbeTimer.write(ml_curEvent.sessionID);
						}
//#endif
						// Write back txSar not_ackd pointer
						txTxSarQuery sndUpd(ml_curEvent.sessionID, txSar.not_ackd, 1);
						// CWR went out on the first segment of this event
						sndUpd.cwrClear = txSar.cwrPending && (ml_sarLoaded || meta.length != 0);
						txEng2txSar_upd_req.write(sndUpd);
					}
				}
				else
				{
					// code duplication, but better timing..
					meta.psh = 0;
					if (txSar.usableWindow >= sessionMSS)
					{
						// We stay in this state and sent immediately another packet
						txSar.not_ackd += sessionMSS;
						meta.length = sessionMSS;
					}
					else
					{
						// Check if we sent >= MSS data
//#if !(TCP_NODELAY)
						if (txSar.ackd == txSar.not_ackd)
//#endif
						{
							txSar.not_ackd += txSar.usableWindow;
							meta.length = txSar.usableWindow;
						}
						// Set probe Timer to try again later
						txEng2timer_setProbeTimer.write(ml_curEvent.sessionID);
						txTxSarQuery sndUpd(ml_curEvent.sessionID, txSar.not_ackd, 1);
						// CWR went out on the first segment of this event
						sndUpd.cwrClear = txSar.cwrPending && (ml_sarLoaded || meta.length != 0);
						txEng2txSar_upd_req.write(sndUpd);
						ml_FsmState = 0;
					}
				}

				if (meta.length != 0)
				{
					txBufferReadCmd.write(mmCmd(pkgAddr, meta.length));
				}
				// Send a packet only if there is data or we want to send an empty probing message
				if (meta.length != 0)// || ml_curEvent.retransmit) //TODO retransmit boolean currently not set, should be removed
				{
					txEng_ipMetaFifoOut.write(ipMetaEct | (meta.length + (meta.ts ? 12 : 0)));
					txEng_tcpMetaFifoOut.write(meta);
					txEng_isLookUpFifoOut.write(true);
					txEng2sLookup_rev_req.write(ml_curEvent.sessionID);

					// Only set RT timer if we actually send sth, TODO only set if we change state and sent sth
					txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID));
				}//TODO if probe send msg length 1
				ml_sarLoaded = true;
				txSarReg = txSar;

				#ifndef __SYNTHESIS__
				std::cout<<"TX";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<txSar.not_ackd;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<ml_curEvent.length<<std::endl;	
				#endif
			}
			break;
#endif
		case RT:
			// RT load cycle: fetch the SAR entries and precompute everything
			// the retransmit loop (state 2) needs as offsets relative to
			// snd_una. Comparing small window offsets instead of chaining
			// 32bit modular sequence compares keeps the per-cycle logic of
			// the loop short (the old single-state loop was ~75 logic levels).
			if (!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty())
			{
				rxSar2txEng_rsp.read(rxSar);
				txTxSarReply txSar = txSar2txEng_upd_rsp.read();

				// retransmission: the outstanding RTT sample is no longer
				// unambiguous, discard it (Karn's algorithm)
				txEng2rtt_event.write(rttEvent(ml_curEvent.sessionID, 0, 1));

				// per-session effective MSS (min(peer MSS, local MSS), set at
				// connection setup); guard against uninitialized entries.
				// The 12B timestamps option eats into the payload budget.
				ap_uint<16> sessionMSS = (txSar.mss == 0) ? (ap_uint<16>)MSS : txSar.mss;
				if (rxSar.tsEnabled)
				{
					sessionMSS -= 12;
				}
				// usedLength counts the FIN's phantom sequence byte once finSent
				// is set; retransmitting it as payload emitted a bogus 1-byte
				// data segment at the FIN's seq number. Exclude it here; when all
				// data is resent the FIN itself is regenerated via FIN below.
				ap_uint<WINDOW_BITS> flight = txSar.usedLength - (txSar.finSent ? 1 : 0);

				// Decrease Slow Start Threshold, only on first RT from retransmitTimer
				if (ml_curEvent.rt_count == 1)
				{
					if (flight > (4*sessionMSS)) // max( FlightSize/2, 2*MSS) RFC:5681
					{
						slowstart_threshold = flight/2;
					}
					else
					{
						slowstart_threshold = (2 * sessionMSS);
					}
					txEng2txSar_upd_req.write(txTxSarRtQuery(ml_curEvent.sessionID, slowstart_threshold));
				}

				// RFC 2018 selective retransmit: peer SACK blocks as offsets
				// from snd_una. A block is skipped when the retransmit position
				// lies in it and it ends inside the outstanding data; a segment
				// is clamped at a block start that lies inside the outstanding
				// data.
				ap_uint<32> sOff1 = txSar.peerSackStart - txSar.ackd;
				ap_uint<32> eOff1 = txSar.peerSackEnd - txSar.ackd;
				ap_uint<32> sOff2 = txSar.peerSackStart2 - txSar.ackd;
				ap_uint<32> eOff2 = txSar.peerSackEnd2 - txSar.ackd;
				ml_rtSkip1 = txSar.peerSackValid && (eOff1 != 0) && (eOff1 <= txSar.usedLength)
								&& (sOff1[31] == 1 || sOff1 < eOff1);
				ml_rtSkip2 = txSar.peerSackValid2 && (eOff2 != 0) && (eOff2 <= txSar.usedLength)
								&& (sOff2[31] == 1 || sOff2 < eOff2);
				ml_rtClamp1 = txSar.peerSackValid && (sOff1 != 0) && (sOff1 <= txSar.usedLength);
				ml_rtClamp2 = txSar.peerSackValid2 && (sOff2 != 0) && (sOff2 <= txSar.usedLength);
				// a block that starts before snd_una is skipped from offset 0
				ml_rtStart1 = (sOff1[31] == 1) ? (ap_uint<WINDOW_BITS+1>)0 : (ap_uint<WINDOW_BITS+1>)sOff1(WINDOW_BITS, 0);
				ml_rtStart2 = (sOff2[31] == 1) ? (ap_uint<WINDOW_BITS+1>)0 : (ap_uint<WINDOW_BITS+1>)sOff2(WINDOW_BITS, 0);
				ml_rtEnd1 = eOff1(WINDOW_BITS, 0);
				ml_rtEnd2 = eOff2(WINDOW_BITS, 0);
				ml_rtFlight = flight;
				ml_rtMss = sessionMSS;
				ml_rtPos = 0;
				ml_rtSeq = txSar.ackd;

				meta.ackNumb = rxSar.recvd;
				meta.window_size = rxSar.windowSize; //Precalcualted in rx_sar_table ((rxSar.appd - rxSar.recvd) - 1)
				meta.ack = 1; // ACK is always set when session is established
				meta.rst = 0;
				meta.syn = 0;
				meta.fin = 0;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				meta.ece = rxSar.ecePending; //retransmissions/ACKs/FINs: Not-ECT, no CWR
				meta.cwr = 0;
				meta.psh = 0;

				ml_sarLoaded = true;
				txSarReg = txSar;
				ml_FsmState = 2;
			}
			break;
		case ACK:
		case ACK_NODELAY:
		case KEEPALIVE:
			if (!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty())
			{
				rxSar2txEng_rsp.read(rxSar);
				txTxSarReply txSar = txSar2txEng_upd_rsp.read();

				meta.ackNumb = rxSar.recvd;
				// keepalive probe (RFC 1122): one below snd_nxt so the peer
				// must answer with an ACK
				meta.seqNumb = (ml_curEvent.type == KEEPALIVE) ? (ap_uint<32>)(txSar.not_ackd - 1) : txSar.not_ackd;
				meta.window_size = rxSar.windowSize; //Precalcualted in rx_sar_table ((rxSar.appd - rxSar.recvd) - 1)
				meta.length = 0;
				meta.ack = 1;
				meta.rst = 0;
				meta.syn = 0;
				meta.fin = 0;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				meta.ece = rxSar.ecePending; //retransmissions/ACKs/FINs: Not-ECT, no CWR
				meta.cwr = 0;
				meta.psh = 0;
				// RFC 2018: advertise the buffered out-of-order ranges as
				// SACK blocks while receive gaps are open (up to two blocks).
				// RFC 2883: a pending D-SACK block goes first, followed by
				// the first out-of-order range.
				if (rxSar.dsackValid && rxSar.sackEnabled && ml_curEvent.type != KEEPALIVE)
				{
					meta.sack = 1;
					meta.sackStart = rxSar.dsackStart;
					meta.sackEnd = rxSar.dsackStart + rxSar.dsackLen;
					if (rxSar.gap)
					{
						meta.sack2 = 1;
						meta.sackStart2 = rxSar.offset;
						meta.sackEnd2 = rxSar.head;
					}
				}
				else if (rxSar.gap && rxSar.sackEnabled)
				{
					meta.sack = 1;
					meta.sackStart = rxSar.offset;
					meta.sackEnd = rxSar.head;
					if (rxSar.gap2)
					{
						meta.sack2 = 1;
						meta.sackStart2 = rxSar.offset2;
						meta.sackEnd2 = rxSar.head2;
					}
				}
				//ipMeta carries the option length for header-only segments
				txEng_ipMetaFifoOut.write((ap_uint<16>)((meta.sack ? (meta.sack2 ? 20 : 12) : 0) + (meta.ts ? 12 : 0)));
				txEng_tcpMetaFifoOut.write(meta);
				txEng_isLookUpFifoOut.write(true);
				txEng2sLookup_rev_req.write(ml_curEvent.sessionID);
				ml_FsmState = 0;

				#ifndef __SYNTHESIS__
				std::cout<<"TX_ACK";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<txSar.not_ackd;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<ml_curEvent.length<<std::endl;	
				#endif
			}
			break;
		case SYN:
			if (((ml_curEvent.rt_count != 0) && !txSar2txEng_upd_rsp.empty()) || (ml_curEvent.rt_count == 0))
			{
				txTxSarReply txSar;
				if (ml_curEvent.rt_count != 0)
				{
					txSar = txSar2txEng_upd_rsp.read();
					meta.seqNumb = txSar.ackd;
				}
				else
				{
					// txSar.not_ackd = ml_randomValue; // FIXME better rand()
					// ml_randomValue = (ml_randomValue* 8) xor ml_randomValue;
					// meta.seqNumb = txSar.not_ackd;
					txSar.not_ackd = (ml_randomValue ^ ((ap_uint<32>)ml_curEvent.sessionID << 16)) + isnClock; //LFSR + time + session mix (was: <<6 with constant low bits)
					
					meta.seqNumb = txSar.not_ackd;
					ml_randomValue = (ml_randomValue* 8) xor ml_randomValue;
					txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID, txSar.not_ackd+1, 1, 1));
					// new connection: reset the RTT estimator state
					txEng2rtt_event.write(rttEvent(ml_curEvent.sessionID, 0, 2));
				}
				meta.ackNumb = 0;
				//meta.seqNumb = txSar.not_ackd;
				meta.window_size = 0xFFFF;
				meta.length = 8; // MSS(4) + SACK-Permitted(2) + padding(2)
				meta.ack = 0;
				meta.rst = 0;
				meta.syn = 1;
				meta.fin = 0;
				meta.sack = 1; // offer SACK-Permitted (RFC 2018)
				meta.sack2 = 0;
				meta.ts = 0;
				meta.ece = 0; //ECN is never requested (cf. Linux tcp_ecn=2)
				meta.cwr = 0;
				meta.psh = 0;
#if (WINDOW_SCALE)
				meta.length = 12; // MSS(4) + SACKperm(2) + WS(3) + padding(3)
				meta.win_shift = WINDOW_SCALE_BITS;
#endif
				if (TCP_TS_OPTION)
				{
					// offer RFC 7323 timestamps:
					// MSS(4) + SACKperm(2) + TS(10) [+ WS(3) + NOP(1)]
					meta.ts = 1;
					meta.tsEcr = 0;
#if (WINDOW_SCALE)
					meta.length = 20;
#else
					meta.length = 16;
#endif
				}

				txEng_ipMetaFifoOut.write(meta.length);
				txEng_tcpMetaFifoOut.write(meta);
				txEng_isLookUpFifoOut.write(true);
				txEng2sLookup_rev_req.write(ml_curEvent.sessionID);
				// set retransmit timer
				txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID, SYN));
				ml_FsmState = 0;

				#ifndef __SYNTHESIS__
				std::cout<<"TX_SYN";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<txSar.not_ackd;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<ml_curEvent.length<<std::endl;	
				#endif
			}
			break;
		case SYN_ACK:
			if (!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty())
			{
				rxSar2txEng_rsp.read(rxSar);
				txTxSarReply txSar = txSar2txEng_upd_rsp.read();

				// construct SYN_ACK message
				meta.ackNumb = rxSar.recvd;
				meta.window_size = 0xFFFF;
				meta.length = 4; // For MSS Option, 4 bytes
				meta.ack = 1;
				meta.rst = 0;
				meta.syn = 1;
				meta.fin = 0;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = 0;
				if (ml_curEvent.rt_count != 0)
				{
					meta.seqNumb = txSar.ackd;
				}
				else
				{
					// txSar.not_ackd = ml_randomValue; // FIXME better rand();
					// ml_randomValue = (ml_randomValue* 8) xor ml_randomValue;
					// meta.seqNumb = txSar.not_ackd;
					txSar.not_ackd = (ml_randomValue ^ ((ap_uint<32>)ml_curEvent.sessionID << 16)) + isnClock; //LFSR + time + session mix (was: <<6 with constant low bits)
					
					meta.seqNumb = txSar.not_ackd;
					ml_randomValue = (ml_randomValue* 8) xor ml_randomValue;
					txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID, txSar.not_ackd+1, 1, 1));
					// new connection: reset the RTT estimator state
					txEng2rtt_event.write(rttEvent(ml_curEvent.sessionID, 0, 2));
				}

#if (WINDOW_SCALE)
				// An additional 4 bytes for WScale option -> total: 8 bytes
				if (rxSar.win_shift != 0)
				{
					meta.length = 8;
				}
				meta.win_shift = rxSar.win_shift;
#endif
				// echo SACK-Permitted if the peer's SYN offered it (RFC 2018)
				if (rxSar.sackEnabled)
				{
					meta.sack = 1;
					meta.length = (meta.length == 4) ? (ap_uint<16>)8 : (ap_uint<16>)12;
				}
				// echo RFC 7323 timestamps if the peer's SYN carried them;
				// the option layout is then always the fixed 20B one
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				if (meta.ts)
				{
					meta.length = 20;
				}
				// ECN-setup SYN-ACK (RFC 3168 6.1.1): ECE set, CWR clear
				meta.ece = rxSar.ecnEnabled;
				meta.cwr = 0;
				meta.psh = 0;

				txEng_ipMetaFifoOut.write(meta.length);
				txEng_tcpMetaFifoOut.write(meta);
				txEng_isLookUpFifoOut.write(true);
				txEng2sLookup_rev_req.write(ml_curEvent.sessionID);

				// set retransmit timer
				txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID, SYN_ACK));
				ml_FsmState = 0;

				#ifndef __SYNTHESIS__
				std::cout<<"TX_SYN_ACK";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<txSar.not_ackd;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<ml_curEvent.length<<std::endl;	
				#endif
			}
			break;
		case FIN:
			if ((!rxSar2txEng_rsp.empty() && !txSar2txEng_upd_rsp.empty()) || ml_sarLoaded)
			{
				txTxSarReply txSar;
				if (!ml_sarLoaded)
				{
					rxSar2txEng_rsp.read(rxSar);
					txSar = txSar2txEng_upd_rsp.read();
				}
				else
				{
					txSar = txSarReg;
				}

				//construct FIN message
				meta.ackNumb = rxSar.recvd;
				//meta.seqNumb = txSar.not_ackd;
				meta.window_size = rxSar.windowSize; //Precalcualted in rx_sar_table ((rxSar.appd - rxSar.recvd) - 1)
				meta.length = 0;
				meta.ack = 1; // has to be set for FIN message as well
				meta.rst = 0;
				meta.syn = 0;
				meta.fin = 1;
				meta.sack = 0;
				meta.sack2 = 0;
				meta.ts = rxSar.tsEnabled;
				meta.tsEcr = rxSar.tsRecent;
				meta.ece = rxSar.ecePending; //retransmissions/ACKs/FINs: Not-ECT, no CWR
				meta.cwr = 0;
				meta.psh = 0;

				// Check if retransmission, in case of RT, we have to reuse not_ackd number
				if (ml_curEvent.rt_count != 0)
				{
					meta.seqNumb = txSar.not_ackd-1; //Special case, or use ackd?
				}
				else
				{
					meta.seqNumb = txSar.not_ackd;
					// Check if all data is sent, otherwise we have to delay FIN message
					// Set fin flag, such that probeTimer is informed
#if !(TCP_NODELAY)
					if (txSar.app == txSar.not_ackd(WINDOW_BITS-1, 0))
#endif
					{
						txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID, txSar.not_ackd+1, 1, 0, true, true));
					}
#if !(TCP_NODELAY)
					else
					{
						txEng2txSar_upd_req.write(txTxSarQuery(ml_curEvent.sessionID, txSar.not_ackd, 1, 0, true, false));
					}
#endif
				}

				// Check if there is a FIN to be sent //TODO maybe restruce this
#if !(TCP_NODELAY)
				if (meta.seqNumb(WINDOW_BITS-1, 0) == txSar.app)
#endif
				{
					txEng_ipMetaFifoOut.write((ap_uint<16>)(meta.ts ? 12 : 0));
					txEng_tcpMetaFifoOut.write(meta);
					txEng_isLookUpFifoOut.write(true);
					txEng2sLookup_rev_req.write(ml_curEvent.sessionID);
					// set retransmit timer
					//txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID, FIN));
					txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID));
				}

				ml_FsmState = 0;

				#ifndef __SYNTHESIS__
				std::cout<<"TX_FIN";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<txSar.not_ackd;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" window_size:"<<rxSar.windowSize;
				std::cout<<" ack:"<<meta.ack;
				std::cout<<" rst:"<<meta.rst;
				std::cout<<" syn:"<<meta.syn;
				std::cout<<" fin:"<<meta.fin;
				std::cout<<" length:"<<ml_curEvent.length<<std::endl;	
				#endif
			}
			break;
		case RST:
			// Assumption RST length == 0
			resetEvent = ml_curEvent;
			if (!resetEvent.hasSessionID())
			{
				txEng_ipMetaFifoOut.write(0);
				txEng_tcpMetaFifoOut.write(tx_engine_meta(0, resetEvent.getAckNumb(), 1, 1, 0, 0));
				txEng_isLookUpFifoOut.write(false);
				txEng_tupleShortCutFifoOut.write(ml_curEvent.tuple);
				ml_FsmState = 0;
			}
			else if (!txSar2txEng_upd_rsp.empty())
			{
				txTxSarReply txSar = txSar2txEng_upd_rsp.read();
				txEng_ipMetaFifoOut.write(0);
				txEng_isLookUpFifoOut.write(true);
				txEng2sLookup_rev_req.write(resetEvent.sessionID); //there is no sessionID??
				//if (resetEvent.getAckNumb() != 0)
				//{
					txEng_tcpMetaFifoOut.write(tx_engine_meta(txSar.not_ackd, resetEvent.getAckNumb(), 1, 1, 0, 0));
				/*}
				/else
				{
					metaDataFifoOut.write(tx_engine_meta(txSar.not_ackd, rxSar.recvd, 1, 1, 0, 0));
				}*/
					ml_FsmState = 0;
			}
			break;
		} //switch
		break;
	case 2:
		// RT loop: per cycle either skip one SACKed block or emit one segment
		{
			bool inBlock1 = ml_rtSkip1 && (ml_rtPos >= ml_rtStart1) && (ml_rtPos < ml_rtEnd1);
			bool inBlock2 = ml_rtSkip2 && (ml_rtPos >= ml_rtStart2) && (ml_rtPos < ml_rtEnd2);
			if (inBlock1)
			{
				ml_rtSeq += (ml_rtEnd1 - ml_rtPos);
				ml_rtPos = ml_rtEnd1;
			}
			else if (inBlock2)
			{
				ml_rtSeq += (ml_rtEnd2 - ml_rtPos);
				ml_rtPos = ml_rtEnd2;
			}
			else
			{
				// remaining data, then the segment is the minimum of MSS,
				// the remaining data and the distance to a SACK block start
				ap_uint<WINDOW_BITS+1> remaining = (ml_rtPos >= ml_rtFlight) ? (ap_uint<WINDOW_BITS+1>)0 : (ap_uint<WINDOW_BITS+1>)(ml_rtFlight - ml_rtPos);
				ap_uint<WINDOW_BITS+1> tillSack1 = (ml_rtClamp1 && (ml_rtStart1 > ml_rtPos)) ? (ap_uint<WINDOW_BITS+1>)(ml_rtStart1 - ml_rtPos) : (ap_uint<WINDOW_BITS+1>)BUFFER_SIZE;
				ap_uint<WINDOW_BITS+1> tillSack2 = (ml_rtClamp2 && (ml_rtStart2 > ml_rtPos)) ? (ap_uint<WINDOW_BITS+1>)(ml_rtStart2 - ml_rtPos) : (ap_uint<WINDOW_BITS+1>)BUFFER_SIZE;
				ap_uint<WINDOW_BITS+1> minA = (remaining < ml_rtMss) ? remaining : (ap_uint<WINDOW_BITS+1>)ml_rtMss;
				ap_uint<WINDOW_BITS+1> minB = (tillSack1 < tillSack2) ? tillSack1 : tillSack2;
				ap_uint<WINDOW_BITS+1> segLen = (minA < minB) ? minA : minB;
				bool lastSegment = (segLen == remaining);
				// end of a fast retransmit burst: report where it stopped, the
				// rx engine sends the next burst on a partial ACK covering it
				if (ml_curEvent.rt_count == 0 && (lastSegment || ml_segmentCount == 3))
				{
					txTxSarQuery rtHighUpd(ml_curEvent.sessionID, ml_rtSeq + segLen, 1);
					rtHighUpd.rtHighWrite = 1;
					txEng2txSar_upd_req.write(rtHighUpd);
				}

				meta.seqNumb = ml_rtSeq;
				meta.length = segLen;
				meta.psh = lastSegment;

				// Construct address from the current retransmit position
				ap_uint<32> pkgAddr = 0;
				pkgAddr(31, 30) = 0x00; //TODO: this is combined with addr offset calculation in mem_inf to separate rx and tx
				pkgAddr(29, WINDOW_BITS) = ml_curEvent.sessionID(13, 0);
				pkgAddr(WINDOW_BITS-1, 0) = ml_rtSeq(WINDOW_BITS-1, 0);

				if (!lastSegment)
				{
					if (ml_curEvent.rt_count != 0)
					{
						// RFC 5681: after an RTO the loss window is one
						// full-sized segment - retransmit only the first
						// unacked segment and let the ACK clock drive the
						// rest (fast retransmit, rt_count==0, keeps the
						// bounded go-back-N below)
						ml_FsmState = 0;
					}
					else
					{
						// We stay in this state and sent immediately another packet
						ml_rtSeq += segLen;
						ml_rtPos += segLen;
						// TODO replace with dynamic count, remove this
						if (ml_segmentCount == 3)
						{
							// Should set a probe or sth??
							ml_FsmState = 0;
						}
						ml_segmentCount++;
					}
				}
				else
				{
					if (txSarReg.finSent)
					{
						// all data resent, regenerate the FIN (state 1, SAR loaded).
						// The FIN case reuses snd_nxt-1 only for rt_count != 0; a fast
						// retransmit (rt_count == 0) would otherwise send the FIN at
						// snd_nxt (= FIN seq + 1) and advance snd_nxt again, so every
						// recovery after the FIN shifted the FIN by one and the next
						// retransmission sent a bogus 1-byte data segment.
						ml_curEvent.type = FIN;
						if (ml_curEvent.rt_count == 0)
						{
							ml_curEvent.rt_count = 1;
						}
						ml_FsmState = 1;
					}
					else
					{
						// set RT here???
						ml_FsmState = 0;
					}
				}

				// Only send a packet if there is data
				if (segLen != 0)
				{
					txBufferReadCmd.write(mmCmd(pkgAddr, segLen));
					txEng_ipMetaFifoOut.write(segLen + (meta.ts ? 12 : 0));
					txEng_tcpMetaFifoOut.write(meta);
					txEng_isLookUpFifoOut.write(true);
#if (TCP_NODELAY)
					txEng_isDDRbypass.write(0);
#endif
					txEng2sLookup_rev_req.write(ml_curEvent.sessionID);

					// Only set RT timer if we actually send sth
					txEng2timer_setRetransmitTimer.write(txRetransmitTimerSet(ml_curEvent.sessionID));
				}

				#ifndef __SYNTHESIS__
				std::cout<<"RT";
				std::cout<<std::dec<<" session id:"<<ml_curEvent.sessionID;
				std::cout<<" seqNum:"<<ml_rtSeq;
				std::cout<<" ackNum:"<<rxSar.recvd;
				std::cout<<" length:"<<segLen<<std::endl;
				#endif
			}
		}
		break;
	} //switch
}

/** @ingroup tx_engine
 *  Forwards the incoming tuple from the SmartCam or RX Engine to the 2 header construction modules
 *  @param[in]	sLookup2txEng_rev_rsp
 *  @param[in]	txEng_tupleShortCutFifoIn
 *  @param[in]	txEng_isLookUpFifoIn
 *  @param[out]	txEng_ipTupleFifoOut
 *  @param[out]	txEng_tcpTupleFifoOut
 */
void tupleSplitter(	stream<fourTuple>&		sLookup2txEng_rev_rsp,
					stream<fourTuple>&		txEng_tupleShortCutFifoIn,
					stream<bool>&			txEng_isLookUpFifoIn,
					stream<twoTuple>&		txEng_ipTupleFifoOut,
					stream<fourTuple>&		txEng_tcpTupleFifoOut)
{
//#pragma HLS INLINE off
#pragma HLS pipeline II=1
	static bool ts_getMeta = true;
	static bool ts_isLookUp;

	fourTuple tuple;

	if (ts_getMeta)
	{
		if (!txEng_isLookUpFifoIn.empty())
		{
			txEng_isLookUpFifoIn.read(ts_isLookUp);
			ts_getMeta = false;
		}
	}
	else
	{
		if (!sLookup2txEng_rev_rsp.empty() && ts_isLookUp)
		{
			sLookup2txEng_rev_rsp.read(tuple);
			txEng_ipTupleFifoOut.write(twoTuple(tuple.srcIp, tuple.dstIp));
			txEng_tcpTupleFifoOut.write(tuple);
			ts_getMeta = true;
		}
		else if(!txEng_tupleShortCutFifoIn.empty() && !ts_isLookUp)
		{
			txEng_tupleShortCutFifoIn.read(tuple);
			txEng_ipTupleFifoOut.write(twoTuple(tuple.srcIp, tuple.dstIp));
			txEng_tcpTupleFifoOut.write(tuple);
			ts_getMeta = true;
		}
	}
}

/** @ingroup tx_engine
 * 	Reads the IP header metadata and the IP addresses. From this data it generates the IP header and streams it out.
 *  @param[in]		txEng_ipMetaDataFifoIn
 *  @param[in]		txEng_ipTupleFifoIn
 *  @param[out]		txEng_ipHeaderBufferOut
 */
/*void ipHeaderConstruction(stream<ap_uint<16> >&				txEng_ipMetaDataFifoIn,
							stream<twoTuple>&				txEng_ipTupleFifoIn,
							stream<axiWord>&				txEng_ipHeaderBufferOut)
{
#pragma HLS INLINE off
#pragma HLS pipeline II=1

	enum { WORD_0, WORD_1, WORD_2, WORD_3, WORD_4 };
	static ap_uint<2> ihc_currWord = 0;
	static twoTuple ihc_tuple;

	axiWord sendWord;
	ap_uint<16> length = 0;

	switch(ihc_currWord)
	{
	case WORD_0:
		if (!txEng_ipMetaDataFifoIn.empty())
		{
			txEng_ipMetaDataFifoIn.read(length);
			sendWord.data.range(7, 0) = 0x45;
			sendWord.data.range(15, 8) = 0;
			length = length + 40;
			sendWord.data.range(23, 16) = length(15, 8); //length
			sendWord.data.range(31, 24) = length(7, 0);
			sendWord.data.range(47, 32) = 0;
			sendWord.data.range(50, 48) = 0; //Flags
			sendWord.data.range(63, 51) = 0x0;//Fragment Offset //FIXME why is this here
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			txEng_ipHeaderBufferOut.write(sendWord);
			ihc_currWord++;
		}
		break;
	case WORD_1:
		if (!txEng_ipTupleFifoIn.empty())
		{
			txEng_ipTupleFifoIn.read(ihc_tuple);
			sendWord.data.range(7, 0) = 0x40;
			sendWord.data.range(15, 8) = 0x06; // TCP
			sendWord.data.range(31, 16) = 0; // CS
			sendWord.data.range(63, 32) = ihc_tuple.srcIp; // srcIp
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			txEng_ipHeaderBufferOut.write(sendWord);
			ihc_currWord++;
		}
		break;
	case WORD_2:
		sendWord.data.range(31, 0) = ihc_tuple.dstIp; // dstIp
		sendWord.keep = 0x0F;
		sendWord.last = 1;
		txEng_ipHeaderBufferOut.write(sendWord);
		ihc_currWord = 0;
		break;
	} //switch
}*/

//IMPORT INSTEAD of COPY //TODO or move to IP Output Handler
template <int WIDTH>
void generate_ipv4( //stream<ipv4Meta>&    txEng_ipMetaDataFifoIn,
			stream<ap_uint<17> >&				txEng_ipMetaDataFifoIn,
			stream<twoTuple>&				txEng_ipTupleFifoIn,
          stream<net_axis<WIDTH> >&  tx_shift2ipv4Fifo,
          stream<net_axis<WIDTH> >&  m_axis_tx_data)
          //ap_uint<32>      local_ipv4_address)
{
#pragma HLS INLINE off
#pragma HLS pipeline II=1

  enum fsmStateType {META, HEADER, PARTIAL_HEADER, BODY};
  static fsmStateType gi_state=META;
  static ipv4Header<WIDTH> header;

  switch (gi_state)
  {
  case META:
    //if (!txEng_ipMetaDataFifoIn.empty())
	if (!txEng_ipMetaDataFifoIn.empty() && !txEng_ipTupleFifoIn.empty())
    {
      //txEng_ipMetaDataFifoIn.read();
	  ap_uint<17> ipMeta = txEng_ipMetaDataFifoIn.read();
	  ap_uint<16> metaLength = ipMeta(15, 0);
	  twoTuple tuples = txEng_ipTupleFifoIn.read();
      header.clear();

      //length = meta.length + 20; //was adding +40
	  ap_uint<16> length = metaLength + 40;
	  // std::cout << "length: " << length << std::endl;
      header.setLength(length);
      header.setDstAddr(tuples.dstIp);
      header.setSrcAddr(tuples.srcIp);
      header.setProtocol(TCP_PROTOCOL);
      // ECN-capable transport, ECT(0), on new data of an ECN session
      header.setECN(ipMeta[16] ? 2 : 0);
      // DF: with a constant IP ID (0) Linux GRO aggregates only segments that
      // carry DF (atomic datagrams); without it every segment was flushed on
      // its own and a single flow was bound by one receiver core.
      header.setDontFragment();
      if (IPV4_HEADER_SIZE >= WIDTH)
      {
		// std::cout << "switched to IP HEADER" << std::endl;
        gi_state = HEADER;
      }
      else
      {
		// std::cout << "switched to IP PARTIAL HEADER" << std::endl;
        gi_state = PARTIAL_HEADER;
      }
    }
    break;
  case HEADER:
  {
	net_axis<WIDTH> sendWord;
    if (header.consumeWord(sendWord.data) < (WIDTH/8))
    {
      /*currWord.keep = 0xFFFFFFFF; //TODO, set as much as required
      currWord.last = 0;
      m_axis_tx_data.write(currWord);*/
		// std::cout << "switched to IP PARTIAL HEADER" << std::endl;
      gi_state = PARTIAL_HEADER;
    }
    //else
    {
      sendWord.keep = 0xFFFFFFFF; //TODO, set as much as required
      sendWord.last = 0;
      m_axis_tx_data.write(sendWord);
      //gi_state = PARTIAL_HEADER;
    }
    break;
  }
  case PARTIAL_HEADER:
    if (!tx_shift2ipv4Fifo.empty())
    {
      net_axis<WIDTH> currWord = tx_shift2ipv4Fifo.read();
      header.consumeWord(currWord.data);
      m_axis_tx_data.write(currWord);
      gi_state = BODY;
	  // std::cout << "IP PARTIAL: ";
	  // printLE(std::cout, currWord);
	  // std::cout << std::endl;

      if (currWord.last)
      {
        gi_state = META;
      }
    }
    break;
  case BODY:
    if (!tx_shift2ipv4Fifo.empty())
    {
    	net_axis<WIDTH> currWord = tx_shift2ipv4Fifo.read();
		
		// std::cout << "IP BODY: ";// << std::endl;
		// printLE(std::cout, currWord);
	 //  std::cout << std::endl;

      m_axis_tx_data.write(currWord);
      if (currWord.last)
      {
        gi_state = META;
      }
    }
    break;
  }
}


/** @ingroup tx_engine
 * 	Reads the TCP header metadata and the IP tuples. From this data it generates the TCP pseudo header and streams it out.
 *  @param[in]		tcpMetaDataFifoIn
 *  @param[in]		tcpTupleFifoIn
 *  @param[out]		dataOut
 *  @TODO this should be better, cleaner
 */
//FIXME clean this up, code duplication
/*void pseudoHeaderConstruction(stream<tx_engine_meta>&		tcpMetaDataFifoIn,
								stream<fourTuple>&			tcpTupleFifoIn,
								stream<axiWord>&			dataOut)
{
#pragma HLS INLINE off
#pragma HLS pipeline II=1

	enum { WORD_0, WORD_1, WORD_2, WORD_3, WORD_4 };
	static ap_uint<3> phc_currWord = 0;
	axiWord sendWord;
	static tx_engine_meta phc_meta;
	static fourTuple phc_tuple;
	//static bool phc_done = true;
	ap_uint<16> length = 0;

	/*if (phc_done && !tcpMetaDataFifoIn.empty())
	{
		tcpMetaDataFifoIn.read(phc_meta);
		phc_done = false;
		//Adapt window, if too small close completely
		/*if(phc_meta.window_size < (MY_MSS/2))
		{
			phc_meta.window_size = 0;
		}*//*
	}
	else if (!phc_done)
	{*/
		/*switch(phc_currWord)
		{
		case WORD_0:
			if (!tcpTupleFifoIn.empty() && !tcpMetaDataFifoIn.empty())
			{
				tcpTupleFifoIn.read(phc_tuple);
				tcpMetaDataFifoIn.read(phc_meta);
				sendWord.data.range(31, 0) = phc_tuple.srcIp;
				sendWord.data.range(63, 32) = phc_tuple.dstIp;
				sendWord.keep = 0xFF;
				sendWord.last = 0;
				dataOut.write(sendWord);
				phc_currWord++;
			}
			break;
		case WORD_1:
			sendWord.data.range(7, 0) = 0x00;
			sendWord.data.range(15, 8) = 0x06; // TCP
			length = phc_meta.length + 0x14;  // 20 bytes for the header
			sendWord.data.range(23, 16) = length(15, 8);
			sendWord.data.range(31, 24) = length(7, 0);
			sendWord.data.range(47, 32) = phc_tuple.srcPort; // srcPort
			sendWord.data.range(63, 48) = phc_tuple.dstPort; // dstPort
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			dataOut.write(sendWord);
			phc_currWord++;
			break;
		case WORD_2:
			// Insert SEQ number
			sendWord.data(7, 0)   = phc_meta.seqNumb(31, 24);
			sendWord.data(15, 8)  = phc_meta.seqNumb(23, 16);
			sendWord.data(23, 16) = phc_meta.seqNumb(15, 8);
			sendWord.data(31, 24) = phc_meta.seqNumb(7, 0);
			// Insert ACK number
			sendWord.data(39, 32) = phc_meta.ackNumb(31, 24);
			sendWord.data(47, 40) = phc_meta.ackNumb(23, 16);
			sendWord.data(55, 48) = phc_meta.ackNumb(15, 8);
			sendWord.data(63, 56) = phc_meta.ackNumb(7, 0);
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			dataOut.write(sendWord);
			phc_currWord++;
			break;
		case WORD_3:
			sendWord.data(3,1) = 0; // reserved
			sendWord.data(7, 4) = (0x5 + phc_meta.syn); //data offset
			/* Control bits:
			 * [8] == FIN
			 * [9] == SYN
			 * [10] == RST
			 * [11] == PSH
			 * [12] == ACK
			 * [13] == URG
			 */
			/*sendWord.data[0] = 0; //NS bit
			sendWord.data[8] = phc_meta.fin; //control bits
			sendWord.data[9] = phc_meta.syn;
			sendWord.data[10] = phc_meta.rst;
			sendWord.data[11] = 0;
			sendWord.data[12] = phc_meta.ack;
			sendWord.data(15, 13) = 0; //some other bits
			//sendWord.data.range(31, 16) = phc_meta.window_size; //check if at least half the size FIXME
			sendWord.data.range(23, 16) = phc_meta.window_size(15, 8);
			sendWord.data.range(31, 24) = phc_meta.window_size(7, 0);
			sendWord.data.range(63, 32) = 0; //urgPointer & checksum
			sendWord.keep = 0xFF;
			sendWord.last = (phc_meta.length == 0);
			dataOut.write(sendWord);
			if (!phc_meta.syn)
			{
				phc_currWord = 0;
			}
			else
			{
				phc_currWord++;
			}
			//phc_done = true;
			break;
		case WORD_4: // Only used for SYN and MSS negotiation
			sendWord.data(7, 0) = 0x02; // Option Kind
			sendWord.data(15, 8) = 0x04; // Option length
			sendWord.data(31, 16) = 0xB405; // 0x05B4 = 1460
			sendWord.data(63, 32) = 0;
			sendWord.keep = 0x0F;
			sendWord.last = 1;//(phc_meta.length == 0x04); //OR JUST SET TO 1
			dataOut.write(sendWord);
			phc_currWord = 0;
			break;
		} //switch
	//} //else
}*/

template <int WIDTH>
void pseudoHeaderConstructionNew(stream<tx_engine_meta>&		tcpMetaDataFifoIn,
								stream<fourTuple>&			tcpTupleFifoIn,
								stream<net_axis<WIDTH> >&		dataIn,
								stream<net_axis<WIDTH> >&		dataOut)
{
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	enum fsmState {META, HEADER, PARTIAL_HEADER, BODY, HEADER_MSS_OPTION, HEADER_OPT_WORD2, HEADER_SACK_OPTION, HEADER_SACK_WORD2, HEADER_SACK_WORD3,
					HEADER_TS_SYN_W2, HEADER_TS_SYN_W3, HEADER_TS_WORD1, HEADER_TS_WORD2, HEADER_TS_SACK_W3, HEADER_TS_SACK_W4, TS_BODY, TS_BODY_FLUSH};
	static fsmState state = META;
	static tcpFullPseudoHeader<WIDTH> header; //size 256Bit
	static bool hasBody = false;
	static bool isSYN = false;
	static ap_uint<4> win_shift = 0;
	static bool hasSack = false;
	static ap_uint<32> sackStart = 0;
	static ap_uint<32> sackEnd = 0;
	static bool hasSack2 = false;
	static ap_uint<32> sackStart2 = 0;
	static ap_uint<32> sackEnd2 = 0;
	static bool hasTs = false;
	static ap_uint<32> tsEcrReg = 0;
	// free-running local timestamp clock (RFC 7323 TSval); the process body
	// executes every cycle, >>17 gives ~0.84ms granularity at 156.25MHz
	static ap_uint<49> tsClockCnt = 0;
	tsClockCnt++;
	ap_uint<32> tsVal = tsClockCnt(48, 17);
	// carry for the 4-byte body realignment behind the 12B timestamps option
	static ap_uint<32> tsCarry = 0;
	static ap_uint<4> tsCarryKeep = 0;

	switch (state)
	{
	case META:
		if (!tcpMetaDataFifoIn.empty() && !tcpTupleFifoIn.empty())
		{
			tx_engine_meta meta = tcpMetaDataFifoIn.read();
			fourTuple tuple = tcpTupleFifoIn.read();

			header.clear();
			header.setSrcAddr(tuple.srcIp);
			header.setDstAddr(tuple.dstIp);
			// TCP length: payload/options + 20B base header; on non-SYN
			// segments the TS option (12B) and pure-ACK SACK blocks (12/20B)
			// are not counted in meta.length
			header.setLength(meta.length + 0x14
					+ ((!meta.syn && meta.ts) ? 12 : 0)
					+ ((!meta.syn && meta.sack) ? (meta.sack2 ? 20 : 12) : 0));
			header.setSrcPort(tuple.srcPort);
			header.setDstPort(tuple.dstPort);
			header.setSeqNumb(meta.seqNumb);
			header.setAckNumb(meta.ackNumb);
#if (WINDOW_SCALE)
			win_shift = meta.win_shift;
#endif
			hasSack = meta.sack;
			sackStart = meta.sackStart;
			sackEnd = meta.sackEnd;
			hasSack2 = meta.sack2;
			sackStart2 = meta.sackStart2;
			sackEnd2 = meta.sackEnd2;
			hasTs = meta.ts; //SYN: TS inside the SYN option layout; else 12B TS block
			tsEcrReg = meta.tsEcr;
			if (meta.syn)
			{
				// meta.length carries the option byte count (multiple of 4)
				header.setDataOffset(0x5 + (meta.length >> 2));
			}
			else
			{
				header.setDataOffset(0x5 + (meta.ts ? 3 : 0) + (meta.sack ? (meta.sack2 ? 5 : 3) : 0));
			}
			//flags
			header.setFinFlag(meta.fin);
			header.setSynFlag(meta.syn);
			header.setRstFlag(meta.rst);
			header.setAckFlag(meta.ack);
			header.setEceFlag(meta.ece);
			header.setCwrFlag(meta.cwr);
			header.setPshFlag(meta.psh);

			hasBody = meta.length != 0 && !meta.syn;
			isSYN = meta.syn;


			header.setWindowSize(meta.window_size);
			header.setChecksum(0);

			if (WIDTH > 256 && hasBody)
			{
				state = PARTIAL_HEADER;
			}
			else
			{
				// std::cout << "switch to TCP HEADER" << std::endl;
				//TODO handle 512
				state = HEADER;
			}
		}
		break;
	case HEADER:
	{
		net_axis<WIDTH> sendWord;
		sendWord.last = 0;
		ap_uint<8> remainingLength = header.consumeWord(sendWord.data);
		// std::cout << std::dec << "remainingLenght: " << remainingLength << std::endl;
		if (remainingLength < (WIDTH/8))
		//if (header.consumeWord(sendWord.data) < WIDTH)
		{
			if (!isSYN && hasTs && WIDTH <= 256)
			{
				// timestamps option (and possibly a SACK block / the body,
				// realigned by 4 bytes) follow the 20B header
				state = HEADER_TS_WORD1;
			}
			else if (hasBody)
			{
				// std::cout << "switch to TCP BODY" << std::endl;
				state = BODY; //PARTIAL_HEADER;
			}
			else
			{
				if (isSYN && WIDTH <= 256)
				{
					// std::cout << "switch to MSS" << std::endl;
					state = HEADER_MSS_OPTION;
				}
				else if (!isSYN && hasSack && WIDTH <= 256)
				{
					state = HEADER_SACK_OPTION;
				}
				else
				{
					sendWord.last = 1;
					state = META;
				}
			}
		}
		sendWord.keep = 0xffffffff; //Keep for 256bit (size of the header)
		// std::cout << "TCP HEADER: ";
		// printLE(std::cout, sendWord);
		// std::cout << std::endl;

		//In case of WIDTH == 512, we can add the options into the first word
		if (isSYN && WIDTH == 512)
		{
			// MSS negotiation is only used in SYN packets
			sendWord.data(263, 256) = 0x02; // Option Kind
			sendWord.data(271, 264) = 0x04; // Option length
			sendWord.data(287, 272) = reverse((ap_uint<16>)MSS); //0xB405; // 0x05B4 = 1460
#ifndef __SYNTHESIS__
			sendWord.data(511, 288) = 0;
#endif
			sendWord.keep(35,32) = 0xF;
			ap_uint<9> optBit = 288; //next free option bit position
			if (hasSack)
			{
				//SACK-Permitted (RFC 2018)
				sendWord.data(optBit+7, optBit) = 0x04;
				sendWord.data(optBit+15, optBit+8) = 0x02;
				optBit += 16;
			}
#if (WINDOW_SCALE)
			// WSopt negotiation, only send in SYN-ACK if received with SYN as in RFC 7323 1.3
			if (win_shift != 0)
			{
				sendWord.data(optBit+7, optBit) = 0x03; // Option Kind
				sendWord.data(optBit+15, optBit+8) = 0x03; // Option length
				sendWord.data(optBit+23, optBit+16) = win_shift;
				optBit += 24;
			}
#endif
			//pad with NOPs up to the 4-byte option boundary
			while (optBit(4, 3) != 0) //optBit % 32 != 0
			{
				sendWord.data(optBit+7, optBit) = 0x01;
				optBit += 8;
			}
			sendWord.keep((optBit>>3)-1, 32) = -1;
		}
		if (!isSYN && hasSack && WIDTH == 512)
		{
			//single SACK block: NOP NOP kind=5 len=10 start end
			sendWord.data(263, 256) = 0x01;
			sendWord.data(271, 264) = 0x01;
			sendWord.data(279, 272) = 0x05;
			sendWord.data(287, 280) = 0x0A;
			sendWord.data(319, 288) = reverse(sackStart);
			sendWord.data(351, 320) = reverse(sackEnd);
			sendWord.keep(43, 32) = -1;
		}

		dataOut.write(sendWord);
		break;
	}
	//TODO PARTIAL HEADER only required for 512
	case PARTIAL_HEADER:
		if (!dataIn.empty())
		{
			net_axis<WIDTH> currWord = dataIn.read();
			header.consumeWord(currWord.data);
			dataOut.write(currWord);
			state = BODY;
			if (currWord.last)
			{
				state = META;
			}
		}
		break;
	case BODY:
		if (!dataIn.empty())
		{
			net_axis<WIDTH> currWord = dataIn.read();
			dataOut.write(currWord);
			if (currWord.last)
			{
				state = META;
			}
		}
		break;
	case HEADER_MSS_OPTION: //SYN options, first (and possibly only) word
	{
		net_axis<WIDTH> sendWord;
		// MSS is always present on SYN/SYN-ACK
		sendWord.data(7, 0) = 0x02; // Option Kind
		sendWord.data(15, 8) = 0x04; // Option length
		sendWord.data(31, 16) = reverse((ap_uint<16>)MSS); //0xB405; // 0x05B4 = 1460
		sendWord.keep = 0x0F;
		sendWord.last = 1;
		state = META;
#ifndef __SYNTHESIS__
		sendWord.data(63, 32) = 0;
#endif
		if (hasTs)
		{
			// RFC 7323 layout: MSS | SACKperm-or-NOPs | TS(10B) | WS/pad
			sendWord.data(39, 32) = hasSack ? 0x04 : 0x01;
			sendWord.data(47, 40) = hasSack ? 0x02 : 0x01;
			sendWord.data(55, 48) = 0x08; // TS Option Kind
			sendWord.data(63, 56) = 0x0A; // TS Option length
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			state = HEADER_TS_SYN_W2;
		}
		else if (hasSack)
		{
			//SACK-Permitted (RFC 2018)
			sendWord.data(39, 32) = 0x04;
			sendWord.data(47, 40) = 0x02;
			if (win_shift != 0)
			{
				//12B layout: MSS | SACKperm | WS(3) | NOP-pad(3): WS spans words
				sendWord.data(55, 48) = 0x03; // WS Option Kind
				sendWord.data(63, 56) = 0x03; // WS Option length
				sendWord.keep = 0xFF;
				sendWord.last = 0;
				state = HEADER_OPT_WORD2;
			}
			else
			{
				//8B layout: MSS | SACKperm | NOP NOP
				sendWord.data(55, 48) = 0x01;
				sendWord.data(63, 56) = 0x01;
				sendWord.keep = 0xFF;
			}
		}
#if (WINDOW_SCALE)
		else if (win_shift != 0)
		{
			//8B legacy layout: MSS | WS(3) | EOL
			sendWord.data(39, 32) = 0x03; // Option Kind
			sendWord.data(47, 40) = 0x03; // Option length
			sendWord.data(55, 48) = win_shift;
			sendWord.data(63, 56) = 0x0; // End of option list
			sendWord.keep = 0xFF;
		}
#endif
		dataOut.write(sendWord);
		break;
	}
	case HEADER_OPT_WORD2: //rest of the 12B SYN option layout
	{
		net_axis<WIDTH> sendWord;
		sendWord.data = 0;
		sendWord.data(7, 0) = win_shift; //WS shift count (option split over words)
		sendWord.data(15, 8) = 0x01;
		sendWord.data(23, 16) = 0x01;
		sendWord.data(31, 24) = 0x01;
		sendWord.keep = 0x0F;
		sendWord.last = 1;
		dataOut.write(sendWord);
		state = META;
		break;
	}
	case HEADER_SACK_OPTION: //SACK block(s) on a pure ACK: NOP NOP 05 len start
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(7, 0) = 0x01;
		sendWord.data(15, 8) = 0x01;
		sendWord.data(23, 16) = 0x05;
		sendWord.data(31, 24) = hasSack2 ? 0x12 : 0x0A; //10B or 18B option
		sendWord.data(63, 32) = reverse(sackStart);
		sendWord.keep = 0xFF;
		sendWord.last = 0;
		dataOut.write(sendWord);
		state = HEADER_SACK_WORD2;
		break;
	}
	case HEADER_SACK_WORD2: //block 0 right edge (+ block 1 left edge)
	{
		net_axis<WIDTH> sendWord;
		sendWord.data = 0;
		sendWord.data(31, 0) = reverse(sackEnd);
		if (hasSack2)
		{
			sendWord.data(63, 32) = reverse(sackStart2);
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			state = HEADER_SACK_WORD3;
		}
		else
		{
			sendWord.keep = 0x0F;
			sendWord.last = 1;
			state = META;
		}
		dataOut.write(sendWord);
		break;
	}
	case HEADER_SACK_WORD3: //block 1 right edge
	{
		net_axis<WIDTH> sendWord;
		sendWord.data = 0;
		sendWord.data(31, 0) = reverse(sackEnd2);
		sendWord.keep = 0x0F;
		sendWord.last = 1;
		dataOut.write(sendWord);
		state = META;
		break;
	}
	case HEADER_TS_SYN_W2: //SYN timestamps: TSval + TSecr
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(31, 0) = reverse(tsVal);
		sendWord.data(63, 32) = reverse(tsEcrReg);
		sendWord.keep = 0xFF;
		sendWord.last = 0;
		dataOut.write(sendWord);
		state = HEADER_TS_SYN_W3;
		break;
	}
	case HEADER_TS_SYN_W3: //SYN tail: WS option (or NOPs) + NOP pad
	{
		net_axis<WIDTH> sendWord;
		sendWord.data = 0;
		if (win_shift != 0)
		{
			sendWord.data(7, 0) = 0x03;
			sendWord.data(15, 8) = 0x03;
			sendWord.data(23, 16) = win_shift;
			sendWord.data(31, 24) = 0x01;
		}
		else
		{
			sendWord.data(31, 0) = 0x01010101; //NOP NOP NOP NOP
		}
		sendWord.keep = 0x0F;
		sendWord.last = 1;
		dataOut.write(sendWord);
		state = META;
		break;
	}
	case HEADER_TS_WORD1: //non-SYN timestamps: NOP NOP 08 0A TSval
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(7, 0) = 0x01;
		sendWord.data(15, 8) = 0x01;
		sendWord.data(23, 16) = 0x08;
		sendWord.data(31, 24) = 0x0A;
		sendWord.data(63, 32) = reverse(tsVal);
		sendWord.keep = 0xFF;
		sendWord.last = 0;
		dataOut.write(sendWord);
		state = HEADER_TS_WORD2;
		break;
	}
	case HEADER_TS_WORD2: //TSecr + (SACK header | first 4 payload bytes | end)
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(31, 0) = reverse(tsEcrReg);
		if (hasSack)
		{
			//pure ACK with SACK block(s): NOP NOP 05 len follows
			sendWord.data(63, 32) = hasSack2 ? 0x12050101 : 0x0A050101;
			sendWord.keep = 0xFF;
			sendWord.last = 0;
			dataOut.write(sendWord);
			state = HEADER_TS_SACK_W3;
		}
		else if (hasBody)
		{
			//merge the first 4 payload bytes; the rest of the body is
			//realigned by 4 bytes in TS_BODY
			if (!dataIn.empty())
			{
				net_axis<WIDTH> currWord = dataIn.read();
				sendWord.data(63, 32) = currWord.data(31, 0);
				sendWord.keep = 0;
				sendWord.keep(7, 4) = currWord.keep(3, 0);
				sendWord.keep(3, 0) = 0xF;
				tsCarry = currWord.data(63, 32);
				tsCarryKeep = currWord.keep(7, 4);
				sendWord.last = 0;
				if (currWord.last && tsCarryKeep == 0)
				{
					sendWord.last = 1;
					state = META;
				}
				else if (currWord.last)
				{
					state = TS_BODY_FLUSH;
				}
				else
				{
					state = TS_BODY;
				}
				dataOut.write(sendWord);
			}
		}
		else
		{
			//pure ACK/FIN with timestamps only
			sendWord.data(63, 32) = 0;
			sendWord.keep = 0x0F;
			sendWord.last = 1;
			dataOut.write(sendWord);
			state = META;
		}
		break;
	}
	case HEADER_TS_SACK_W3: //SACK block 0 after the timestamps option
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(31, 0) = reverse(sackStart);
		sendWord.data(63, 32) = reverse(sackEnd);
		sendWord.keep = 0xFF;
		sendWord.last = hasSack2 ? 0 : 1;
		dataOut.write(sendWord);
		state = hasSack2 ? HEADER_TS_SACK_W4 : META;
		break;
	}
	case HEADER_TS_SACK_W4: //SACK block 1
	{
		net_axis<WIDTH> sendWord;
		sendWord.data(31, 0) = reverse(sackStart2);
		sendWord.data(63, 32) = reverse(sackEnd2);
		sendWord.keep = 0xFF;
		sendWord.last = 1;
		dataOut.write(sendWord);
		state = META;
		break;
	}
	case TS_BODY: //payload realigned by 4 bytes behind the TS option
		if (!dataIn.empty())
		{
			net_axis<WIDTH> currWord = dataIn.read();
			net_axis<WIDTH> sendWord;
			sendWord.data(31, 0) = tsCarry;
			sendWord.data(63, 32) = currWord.data(31, 0);
			sendWord.keep = 0;
			sendWord.keep(7, 4) = currWord.keep(3, 0);
			sendWord.keep(3, 0) = 0xF;
			tsCarry = currWord.data(63, 32);
			tsCarryKeep = currWord.keep(7, 4);
			sendWord.last = 0;
			if (currWord.last && tsCarryKeep == 0)
			{
				sendWord.last = 1;
				state = META;
			}
			else if (currWord.last)
			{
				state = TS_BODY_FLUSH;
			}
			dataOut.write(sendWord);
		}
		break;
	case TS_BODY_FLUSH: //left-over bytes of the realigned body
	{
		net_axis<WIDTH> sendWord;
		sendWord.data = 0;
		sendWord.data(31, 0) = tsCarry;
		sendWord.keep = tsCarryKeep;
		sendWord.last = 1;
		dataOut.write(sendWord);
		state = META;
		break;
	}
	}//switch
}


/** @ingroup tx_engine
 * In case of the payload had to bread using two DDR commands, it it concatened by this module
 */
template <int WIDTH>
void read_data_stitching(	hls::stream<bool>&			memAccessBreakdown2readPkgStitcher,
							hls::stream<net_axis<WIDTH> >&		readDataIn,
							hls::stream<net_axis<WIDTH> >&		readDataOut)
{
	#pragma HLS PIPELINE II=1
	#pragma HLS INLINE off

	static net_axis<WIDTH> prevWord;
	static bool pkgNeedsMerge = false;
	enum fsmStateType {IDLE, FIRST_PART, STITCH, ATTACH_ALIGNED, RESIDUE};
	static fsmStateType state = IDLE;
	static ap_uint<8> offset = 0;

	switch(state)
	{
	case IDLE:
		if (!memAccessBreakdown2readPkgStitcher.empty() && !readDataIn.empty())
		{
			memAccessBreakdown2readPkgStitcher.read(pkgNeedsMerge);
			net_axis<WIDTH> currWord = readDataIn.read();

			offset = keepToLen(currWord.keep);

			//Check if packet has only 1 word
			if (currWord.last)
			{
				if (pkgNeedsMerge)
				{
					currWord.last = 0;
					//Check if next packet has to be aligned or not
					if (currWord.keep[WIDTH/8-1] == 0)
					{
						//currWord is stored in prevWord
						state = STITCH;
					}
					else
					{
						readDataOut.write(currWord);
						state = ATTACH_ALIGNED;
					}
					
				}
				else //packet does not have to be merged
				{
					readDataOut.write(currWord);
					//We remain in this state
				}
				
			}
			else //packet contains more than 1 word
			{
				readDataOut.write(currWord);
				state = FIRST_PART;
			}
			prevWord = currWord;
		}
		break;
	case FIRST_PART:	// This state outputs the all the data words in the 1st memory access of a segment but the 1st one.
		if (!readDataIn.empty())
		{
			net_axis<WIDTH> currWord = readDataIn.read();
			offset = keepToLen(currWord.keep);

			//Check if end of packet
			if (currWord.last)
			{
				if (pkgNeedsMerge)
				{
					currWord.last = 0;
					//Check if next packet has to be aligned or not
					if (currWord.keep[WIDTH/8-1] == 0)
					{
						//currWord is stored in prevWord
						state = STITCH;
					}
					else
					{
						readDataOut.write(currWord);
						state = ATTACH_ALIGNED;
					}
					
				}
				else //packet does not have to be merged
				{
					readDataOut.write(currWord);
					state = IDLE;
				}
				
			}
			else 
			{
				readDataOut.write(currWord);
				//Remain in this state until last
			}
			prevWord = currWord;
		}
		break;
	case ATTACH_ALIGNED:													// This state handles 2nd mem.access data when no realignment is required
		if (!readDataIn.empty())
		{
			net_axis<WIDTH> currWord = readDataIn.read();
			readDataOut.write(currWord);
			if (currWord.last)
			{
				state = IDLE;
			}
		}
		break;
	case STITCH:
		if (!readDataIn.empty())
		{
			net_axis<WIDTH> sendWord;
			sendWord.last = 0;
			net_axis<WIDTH> currWord = readDataIn.read();

			//Create new word consisting of current and previous word
			// offset specifies how many bytes of prevWord are valid
			sendWord.data((offset*8) -1, 0) = prevWord.data((offset*8) -1, 0);
			sendWord.keep(offset-1, 0) = prevWord.keep(offset -1, 0);

			sendWord.data(WIDTH-1, (offset*8)) = currWord.data(WIDTH - (offset*8) - 1, 0);
			sendWord.keep(WIDTH/8-1, offset) = currWord.keep(WIDTH/8 - offset - 1, 0);
			sendWord.last = (currWord.keep[WIDTH/8 - offset] == 0);

			readDataOut.write(sendWord);
			prevWord.data((offset*8) - 1, 0) = currWord.data(WIDTH-1, WIDTH - (offset*8));
			prevWord.keep(offset - 1, 0) = currWord.keep(WIDTH/8 - 1, WIDTH/8 - offset);
			if (currWord.last)
			{
				state = IDLE;
				if (!sendWord.last)
				{
					state = RESIDUE;
				}
			}
		}
		break;
	case RESIDUE:
		{
			net_axis<WIDTH> sendWord;
			sendWord.data((offset*8) -1, 0) = prevWord.data((offset*8) -1, 0);
			sendWord.keep(offset-1, 0) = prevWord.keep(offset -1, 0);

#ifndef __SYNTHESIS__
			sendWord.data(WIDTH-1, (offset*8)) = 0;
#endif
			sendWord.keep(WIDTH/8-1, offset) = 0;
			sendWord.last = 1;

			readDataOut.write(sendWord);
			state = IDLE;
		}
		break;
	}
}



//TODO call function only when NODELAY
// NetRV patch 0002: the duplicate bypass-stream packet of a segmented app write (code 2) is discarded while
// the payload from memory passes, not before it. Before, the memory data (already valid at the DataMover)
// waited for one word of discarding per word of the app write: TX from memory ran at half the line rate.
// tps_discard counts the duplicates still to discard; the bypass stream holds the app writes in order, so a
// bypass segment (code 1) waits until they are gone.
template <int WIDTH>
void read_data_arbiter(stream<net_axis<WIDTH> >&		txBufferReadData,
#if (TCP_NODELAY)
					stream<ap_uint<2> >&	txEng_isDDRbypass, //0=from mem, 1=bypass, 2=discard dup, and from mem
					stream<net_axis<WIDTH> >&		txApp2txEng_data_stream,
#endif
					stream<net_axis<WIDTH> >&		txEng_tcpSegOut)
{
	#pragma HLS PIPELINE II=1
	#pragma HLS INLINE off

	static ap_uint<2>	tps_state = 0; //TODO rename
	const ap_uint<2> state = tps_state; // this cycle's state
	net_axis<WIDTH> sendWord;
	bool send = false;
#if (TCP_NODELAY)
	static ap_uint<8>	tps_discard = 0;
	bool discardMore = false;
	bool discardDone = false;
	bool discarding = (tps_discard != 0);
	// the one reader of the bypass stream: a duplicate to discard, or (state 2, none left) a segment
	bool bypassSeg = (state == 2) && !discarding;
	if ((discarding || bypassSeg) && !txApp2txEng_data_stream.empty())
	{
		net_axis<WIDTH> currWord = txApp2txEng_data_stream.read();
		if (bypassSeg)
		{
			sendWord = currWord;
			send = true;
			if (currWord.last)
			{
				tps_state = 0;
			}
		}
		else if (currWord.last)
		{
			discardDone = true;
		}
	}
#endif

	switch (state)
	{
	case 0:
#if (TCP_NODELAY)
		if (!txEng_isDDRbypass.empty())
		{
			ap_uint<2> payloadSource = txEng_isDDRbypass.read();
			if (payloadSource == 1)
			{
				tps_state = 2;
			}
			else
			{
				// 2: oversized app write, segmented and sent from memory; its duplicate in the
				// bypass stream is discarded meanwhile
				discardMore = (payloadSource == 2);
				tps_state = 1;
			}
		}
#else
		tps_state = 1;
#endif
		break;
	case 1:
		if (!txBufferReadData.empty())
		{
			net_axis<WIDTH> currWord = txBufferReadData.read();
			sendWord = currWord;
			send = true;
			if (currWord.last)
			{
				tps_state = 0;
			}
		}
		break;
	default: // 2: the bypass stream, above
		break;
	} // switch
	if (send)
	{
		txEng_tcpSegOut.write(sendWord);
	}
#if (TCP_NODELAY)
	if (discardMore && !discardDone)
	{
		tps_discard++;
	}
	else if (discardDone && !discardMore)
	{
		tps_discard--;
	}
#endif
}



//TODO rename & reuse
void txEngMemAccessBreakdown(	hls::stream<mmCmd>&	inputMemAccess,
										hls::stream<mmCmd>&	outputMemAccess,
										hls::stream<bool>&	memAccessBreakdown2txPkgStitcher)
{
	#pragma HLS PIPELINE II=1
	#pragma HLS INLINE off

	static ap_uint<1> txEngBreakdownState = 0;
	static mmCmd cmd;
	static ap_uint<WINDOW_BITS> lengthFirstAccess;

	switch (txEngBreakdownState)
	{
	case 0:
		if (!inputMemAccess.empty())
		{
			inputMemAccess.read(cmd);
			#ifndef __SYNTHESIS__
			std::cout << "TX read cmd: " << cmd.saddr << ", " << cmd.bbt << std::endl;
			#endif
			if ((cmd.saddr(WINDOW_BITS-1, 0) + cmd.bbt) > BUFFER_SIZE)
			{
				lengthFirstAccess = BUFFER_SIZE - cmd.saddr;
				
				memAccessBreakdown2txPkgStitcher.write(true);
				outputMemAccess.write(mmCmd(cmd.saddr, lengthFirstAccess));
				txEngBreakdownState = 1;
			}
			else
			{
				memAccessBreakdown2txPkgStitcher.write(false);
				outputMemAccess.write(cmd);
			}
		}
		break;
	case 1:
	{
			// issue #31: the wrapped second access must continue at the start
			// of THIS session's circular buffer, not at absolute address 0
			ap_uint<32> pkgAddr = cmd.saddr;
			pkgAddr(WINDOW_BITS-1, 0) = 0;
			outputMemAccess.write(mmCmd(pkgAddr, cmd.bbt - lengthFirstAccess));
			txEngBreakdownState = 0;
		break;
	}
	}
}

// Removes the first word in case the WIDTH == 64
template <int WIDTH>
void remove_pseudo_header(hls::stream<net_axis<WIDTH> >&	dataIn,
							hls::stream<net_axis<WIDTH> >&	dataOut)
{
	#pragma HLS PIPELINE II=1
	#pragma HLS INLINE off

	static bool firstWord = true;

	if (!dataIn.empty())
	{
		net_axis<WIDTH> word = dataIn.read();
		// std::cout << "REMOVE: ";
		// printLE(std::cout, word);
		// std::cout << std::endl;

		if (!firstWord || WIDTH > 64)
		{
			dataOut.write(word);
		}
		firstWord = false;
		if (word.last)
		{
			firstWord = true;
		}
	}
}

template<int WIDTH>
void insert_checksum(	hls::stream<ap_uint<16> >&			checksumIn,
						hls::stream<net_axis<WIDTH> >&		dataIn,
						hls::stream<net_axis<WIDTH> >&		dataOut)
{

#pragma HLS PIPELINE II=1

	static ap_uint<2> state = (WIDTH > 128 ? 1 : 0);
	static ap_uint<3> wordCount = 0;

	switch(state)
	{
		case 0:
			if (!dataIn.empty())
			{
				net_axis<WIDTH> word = dataIn.read();
				dataOut.write(word);
				wordCount++;
				if (wordCount == 128/WIDTH)
				{
					wordCount = 0;
					state = 1;
				}
			}
			break;
		case 1:
			//Insert checksum
			if (!checksumIn.empty() && !dataIn.empty())
			{
				ap_uint<16> checksum = checksumIn.read();
				// std::cout << "INSERTING checksum: " << checksum << std::endl;
				net_axis<WIDTH> word = dataIn.read();
				// printLE(std::cout, word);
				// std::cout << std::endl;
				if (WIDTH > 128)
				{
					word.data(143, 128) = reverse(checksum);
				}
				else
				{
					word.data(15, 0) = reverse(checksum);
				}
				dataOut.write(word);
				// std::cout << "after: ";
				// printLE(std::cout, word);
				// std::cout << std::endl;

				state = 2;
				if (word.last)
				{
					state = (WIDTH > 128 ? 1 : 0);
				}
			}
			break;
		case 2:
			if (!dataIn.empty())
			{
				net_axis<WIDTH> word = dataIn.read();
				dataOut.write(word);
				if (word.last)
				{
					state = (WIDTH > 128 ? 1 : 0);
				}
			}
			break;
	}
}

/** @ingroup tx_engine
 *  @param[in]		eventEng2txEng_event
 *  @param[in]		rxSar2txEng_upd_rsp
 *  @param[in]		txSar2txEng_upd_rsp
 *  @param[in]		txBufferReadData
 *  @param[in]		sLookup2txEng_rev_rsp
 *  @param[out]		txEng2rxSar_upd_req
 *  @param[out]		txEng2txSar_upd_req
 *  @param[out]		txEng2timer_setRetransmitTimer
 *  @param[out]		txEng2timer_setProbeTimer
 *  @param[out]		txBufferReadCmd
 *  @param[out]		txEng2sLookup_rev_req
 *  @param[out]		ipTxData
 */
template <int WIDTH>
void tx_engine(	stream<extendedEvent>&			eventEng2txEng_event,
				stream<rxSarReply>&				rxSar2txEng_rsp,
				stream<txTxSarReply>&			txSar2txEng_upd_rsp,
				stream<net_axis<WIDTH> >&			txBufferReadData,
#if (TCP_NODELAY)
				stream<net_axis<WIDTH> >&			txApp2txEng_data_stream,
				stream<ap_uint<16> >&			txApp2txEng_wrDone, // NetRV patch 0003
#endif
				stream<fourTuple>&				sLookup2txEng_rev_rsp,
				stream<ap_uint<17> >&			txEng2rxSar_req,
				stream<txTxSarQuery>&			txEng2txSar_upd_req,
				stream<txRetransmitTimerSet>&	txEng2timer_setRetransmitTimer,
				stream<ap_uint<16> >&			txEng2timer_setProbeTimer,
				stream<mmCmd>&					txBufferReadCmd,
				stream<ap_uint<16> >&			txEng2sLookup_rev_req,
				stream<net_axis<WIDTH> >&				ipTxData,
				stream<ap_uint<1> >&			readCountFifo,
				stream<rttEvent>&				txEng2rtt_event)
{
// #pragma HLS DATAFLOW
#pragma HLS INTERFACE ap_ctrl_none port=return
//#pragma HLS PIPELINE II=1
#pragma HLS INLINE //off

	// Memory Read delay around 76 cycles, 10 cycles/packet, so keep meta of at least 8 packets
	//static stream<tx_engine_meta>		txEng_metaDataFifo("txEng_metaDataFifo");
	static stream<ap_uint<17> >			txEng_ipMetaFifo("txEng_ipMetaFifo");
	static stream<tx_engine_meta>		txEng_tcpMetaFifo("txEng_tcpMetaFifo");
	//#pragma HLS stream variable=txEng_metaDataFifo depth=16
	#pragma HLS stream variable=txEng_ipMetaFifo depth=32
	#pragma HLS stream variable=txEng_tcpMetaFifo depth=32
	//#pragma HLS aggregate  variable=txEng_metaDataFifo compact=bit
	//#pragma HLS aggregate  variable=txEng_ipMetaFifo compact=bit
	#pragma HLS aggregate  variable=txEng_tcpMetaFifo compact=bit

	static hls::stream<net_axis<WIDTH> >		txBufferReadDataStitched("txBufferReadDAtaStitched");
	static hls::stream<net_axis<WIDTH> >		txEng_shift2pseudoFifo("txEng_shift2pseudoFifo");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer0("txEng_tcpPkgBuffer0");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer1("txEng_tcpPkgBuffer1");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer2("txEng_tcpPkgBuffer2");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer3("txEng_tcpPkgBuffer3");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer4("txEng_tcpPkgBuffer4");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer5("txEng_tcpPkgBuffer5");
	static hls::stream<net_axis<WIDTH> >		txEng_tcpPkgBuffer6("txEng_tcpPkgBuffer6");

	#pragma HLS stream variable=txBufferReadDataStitched  depth=2
	#pragma HLS stream variable=txEng_shift2pseudoFifo depth=2
	#pragma HLS stream variable=txEng_tcpPkgBuffer0 depth=2
	#pragma HLS stream variable=txEng_tcpPkgBuffer1 depth=16   // is forwarded immediately, size is not critical
	#pragma HLS stream variable=txEng_tcpPkgBuffer2 depth=256  // critical, has to keep complete packet for checksum computation
	#pragma HLS stream variable=txEng_tcpPkgBuffer3 depth=2
	#pragma HLS stream variable=txEng_tcpPkgBuffer4 depth=2
	#pragma HLS stream variable=txEng_tcpPkgBuffer5 depth=2
	#pragma HLS stream variable=txEng_tcpPkgBuffer6 depth=2

	#pragma HLS aggregate  variable=txBufferReadDataStitched compact=bit
	#pragma HLS aggregate  variable=txEng_shift2pseudoFifo compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer0 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer1 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer2 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer3 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer4 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer5 compact=bit
	#pragma HLS aggregate  variable=txEng_tcpPkgBuffer6 compact=bit

	static stream<subSums<WIDTH/16> >			txEng_subChecksumsFifo("txEng_subChecksumsFifo");
	static stream<ap_uint<16> >			txEng_tcpChecksumFifo("txEng_tcpChecksumFifo");
	#pragma HLS stream variable=txEng_subChecksumsFifo depth=2
	#pragma HLS stream variable=txEng_tcpChecksumFifo depth=4
	#pragma HLS aggregate  variable=txEng_subChecksumsFifo compact=bit

	static stream<fourTuple> 		txEng_tupleShortCutFifo("txEng_tupleShortCutFifo");
	static stream<bool>				txEng_isLookUpFifo("txEng_isLookUpFifo");
	static stream<twoTuple>			txEng_ipTupleFifo("txEng_ipTupleFifo");
	static stream<fourTuple>		txEng_tcpTupleFifo("txEng_tcpTupleFifo");
	#pragma HLS stream variable=txEng_tupleShortCutFifo depth=2
	#pragma HLS stream variable=txEng_isLookUpFifo depth=4
	#pragma HLS stream variable=txEng_ipTupleFifo depth=32
	#pragma HLS stream variable=txEng_tcpTupleFifo depth=32
	#pragma HLS aggregate  variable=txEng_tupleShortCutFifo compact=bit
	#pragma HLS aggregate  variable=txEng_ipTupleFifo compact=bit
	#pragma HLS aggregate  variable=txEng_tcpTupleFifo compact=bit

	static stream<mmCmd> txMetaloader2memAccessBreakdown("txMetaloader2memAccessBreakdown");
	#pragma HLS stream variable=txMetaloader2memAccessBreakdown depth=32
	#pragma HLS aggregate  variable=txMetaloader2memAccessBreakdown compact=bit
	static stream<bool> memAccessBreakdown2txPkgStitcher("memAccessBreakdown2txPkgStitcher");
	#pragma HLS stream variable=memAccessBreakdown2txPkgStitcher depth=32
	
	static stream<ap_uint<2> > txEng_isDDRbypass("txEng_isDDRbypass");
	#pragma HLS stream variable=txEng_isDDRbypass depth=32


	metaLoader(	eventEng2txEng_event,
				rxSar2txEng_rsp,
				txSar2txEng_upd_rsp,
				txEng2rxSar_req,
				txEng2txSar_upd_req,
				txEng2timer_setRetransmitTimer,
				txEng2timer_setProbeTimer,
				txEng_ipMetaFifo,
				txEng_tcpMetaFifo,
				txMetaloader2memAccessBreakdown,
				txEng2sLookup_rev_req,
				txEng_isLookUpFifo,
#if (TCP_NODELAY)
				txEng_isDDRbypass,
				txApp2txEng_wrDone,
#endif
				txEng_tupleShortCutFifo,
				readCountFifo,
				txEng2rtt_event);

	txEngMemAccessBreakdown(txMetaloader2memAccessBreakdown, txBufferReadCmd, memAccessBreakdown2txPkgStitcher);

	tupleSplitter(	sLookup2txEng_rev_rsp,
					txEng_tupleShortCutFifo,
					txEng_isLookUpFifo,
					txEng_ipTupleFifo,
					txEng_tcpTupleFifo);

	//Stitches splitted reads back toghether
	read_data_stitching<WIDTH>(memAccessBreakdown2txPkgStitcher, txBufferReadData, txBufferReadDataStitched);
	//Arbitrates between DRAM and bypass data, concatenas DRAM data if necessary
	read_data_arbiter<WIDTH>(txBufferReadDataStitched,
#if (TCP_NODELAY)
					txEng_isDDRbypass,
					txApp2txEng_data_stream,
#endif
					txEng_tcpPkgBuffer0);

	lshiftWordByOctet<WIDTH, 51>(((TCP_FULL_PSEUDO_HEADER_SIZE%WIDTH)/8), txEng_tcpPkgBuffer0, txEng_shift2pseudoFifo);

	pseudoHeaderConstructionNew<WIDTH>(txEng_tcpMetaFifo, txEng_tcpTupleFifo, txEng_shift2pseudoFifo, txEng_tcpPkgBuffer1);
	
	two_complement_subchecksums<WIDTH, 22>(txEng_tcpPkgBuffer1, txEng_tcpPkgBuffer2, txEng_subChecksumsFifo);
	finalize_ipv4_checksum<WIDTH/16>(txEng_subChecksumsFifo, txEng_tcpChecksumFifo);

	// Removes one word in case of WIDTH=64bit (IP part of pseudo header is 96bit)
	remove_pseudo_header<WIDTH>(txEng_tcpPkgBuffer2, txEng_tcpPkgBuffer3);

	//TODO merge these two shifts
	rshiftWordByOctet<net_axis<WIDTH>, WIDTH, 53>(((96%WIDTH)/8), txEng_tcpPkgBuffer3, txEng_tcpPkgBuffer4);

	insert_checksum<WIDTH>(txEng_tcpChecksumFifo, txEng_tcpPkgBuffer4, txEng_tcpPkgBuffer5);
	
	lshiftWordByOctet<WIDTH, 52>(((IPV4_HEADER_SIZE%WIDTH)/8), txEng_tcpPkgBuffer5, txEng_tcpPkgBuffer6);

	generate_ipv4<WIDTH>(txEng_ipMetaFifo, txEng_ipTupleFifo, txEng_tcpPkgBuffer6, ipTxData);

}

template void tx_engine<DATA_WIDTH>(	stream<extendedEvent>&			eventEng2txEng_event,
				stream<rxSarReply>&				rxSar2txEng_rsp,
				stream<txTxSarReply>&			txSar2txEng_upd_rsp,
				stream<net_axis<DATA_WIDTH> >&			txBufferReadData,
#if (TCP_NODELAY)
				stream<net_axis<DATA_WIDTH> >&			txApp2txEng_data_stream,
				stream<ap_uint<16> >&			txApp2txEng_wrDone, // NetRV patch 0003
#endif
				stream<fourTuple>&				sLookup2txEng_rev_rsp,
				stream<ap_uint<17> >&			txEng2rxSar_req,
				stream<txTxSarQuery>&			txEng2txSar_upd_req,
				stream<txRetransmitTimerSet>&	txEng2timer_setRetransmitTimer,
				stream<ap_uint<16> >&			txEng2timer_setProbeTimer,
				stream<mmCmd>&					txBufferReadCmd,
				stream<ap_uint<16> >&			txEng2sLookup_rev_req,
				stream<net_axis<DATA_WIDTH> >&				ipTxData,
				stream<ap_uint<1> >&			readCountFifo,
				stream<rttEvent>&				txEng2rtt_event);

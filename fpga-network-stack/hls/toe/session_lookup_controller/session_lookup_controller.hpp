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

#include "../toe_internals.hpp"

using namespace hls;

/** @ingroup session_lookup_controller
 *
 */
enum lookupSource {RX, TX_APP};

/** @ingroup session_lookup_controller
 *
 */
enum lookupOp {INSERT, DELETE};

struct slupRouting
{
	bool			isUpdate;
	lookupSource 	source;
	slupRouting()
		:isUpdate(false), source() {}
	slupRouting(bool isUpdate, lookupSource src)
			:isUpdate(isUpdate), source(src) {}
};

/** @ingroup session_lookup_controller
 *  This struct defines the internal storage format of the IP tuple instead of destiantion and source,
 *  my and their is used. When a tuple is sent or received from the tx/rx path it is mapped to the fourTuple struct.
 *  The < operator is necessary for the c++ dummy memory implementation which uses an std::map
 */
struct threeTupleInternal
{
	ap_uint<32> theirIp;
	ap_uint<16>	myPort;
	ap_uint<16> theirPort;
	// local interface (stands for my IP address); last so that the bit
	// positions of the other key fields are those of the single IP core
	ap_uint<IF_ID_BITS> ifId;
	threeTupleInternal()
		:theirIp(0), myPort(0), theirPort(0), ifId(0) {}
	threeTupleInternal(ap_uint<32> theirIp, ap_uint<16> myPort, ap_uint<16> theirPort, ap_uint<IF_ID_BITS> ifId = 0)
	: theirIp(theirIp), myPort(myPort), theirPort(theirPort), ifId(ifId) {}

	bool operator<(const threeTupleInternal& other) const
	{
		if (ifId != other.ifId)
		{
			return ifId < other.ifId;
		}
		if (theirIp < other.theirIp)
		{
			return true;
		}
		else if(theirIp == other.theirIp)
		{
			if (myPort < other.myPort)
			{
				return true;
			}
			else if (myPort == other.myPort)
			{
				if (theirPort < other.theirPort)
				{
					return true;
				}
			}
		}
		return false;
	}
};

/** @ingroup session_lookup_controller
 *
 */
struct sessionLookupQueryInternal
{
	threeTupleInternal	tuple;
	bool				allowCreation;
	lookupSource		source;
	sessionLookupQueryInternal()
		:tuple(), allowCreation(false), source() {}
	sessionLookupQueryInternal(threeTupleInternal tuple, bool allowCreation, lookupSource src)
			:tuple(tuple), allowCreation(allowCreation), source(src) {}
};

/** @ingroup session_lookup_controller
 *
 */
struct rtlSessionLookupRequest
{
	threeTupleInternal	key;
	lookupSource		source;
	rtlSessionLookupRequest()
		:key(), source() {}
	rtlSessionLookupRequest(threeTupleInternal tuple, lookupSource src)
				:key(tuple), source(src) {}
};

/** @ingroup session_lookup_controller
 *
 */
struct rtlSessionUpdateRequest
{
	lookupOp			op;
	threeTupleInternal	key;
	ap_uint<16>			value;
	lookupSource		source;
	rtlSessionUpdateRequest()
		:op(), key(), value(0), source() {}
	rtlSessionUpdateRequest(threeTupleInternal key, ap_uint<16> value, lookupOp op, lookupSource src)
			:key(key), value(value), op(op), source(src) {}
};

/** @ingroup session_lookup_controller
 *
 */
struct rtlSessionLookupReply
{
	threeTupleInternal	key;
	ap_uint<16>			sessionID;
	bool				hit;
	lookupSource		source;
	rtlSessionLookupReply()
		:key(), sessionID(0), hit(false), source() {}
	rtlSessionLookupReply(bool hit, lookupSource src)
			:hit(hit), sessionID(0), source(src), key() {}
	rtlSessionLookupReply(bool hit, ap_uint<16> id, lookupSource src)
			:hit(hit), sessionID(id), source(src), key() {}
};

/** @ingroup session_lookup_controller
 *
 */
struct rtlSessionUpdateReply
{
	lookupOp			op;
	threeTupleInternal	key;
	ap_uint<16>			sessionID;
	bool				success;
	lookupSource		source;
	rtlSessionUpdateReply()
		:op(), key(), sessionID(0), success(false), source() {}
	rtlSessionUpdateReply(lookupOp op, lookupSource src)
			:op(op), source(src), key(), sessionID(0), success(false) {}
	rtlSessionUpdateReply(ap_uint<16> id, lookupOp op, lookupSource src)
			:sessionID(id), op(op), source(src), key(), success(false) {}
};

struct revLupInsert
{
	ap_uint<16>			key;
	threeTupleInternal	value;
	revLupInsert()
		:key(0), value() {};
	revLupInsert(ap_uint<16> key, threeTupleInternal value)
			:key(key), value(value) {}
};

/** Entry of the reverse lookup table (session ID -> tuple). The interface ID
 *  shares a word with the peer port, see reverseLookupTableInterface.
 */
struct revLupEntry
{
	ap_uint<32> theirIp;
	ap_uint<16>	myPort;
	ap_uint<16+IF_ID_BITS> theirPortIf;
	revLupEntry()
		:theirIp(0), myPort(0), theirPortIf(0) {}
	revLupEntry(const threeTupleInternal& t)
			:theirIp(t.theirIp), myPort(t.myPort), theirPortIf((t.ifId, t.theirPort)) {}
	ap_uint<16> theirPort() const { return theirPortIf(15, 0); }
	ap_uint<IF_ID_BITS> ifId() const { return theirPortIf(15+IF_ID_BITS, 16); }
	threeTupleInternal tuple() const { return threeTupleInternal(theirIp, myPort, theirPort(), ifId()); }
};

/** @defgroup session_lookup_controller Session Lookup Controller
 *  @ingroup tcp_module
 */
void session_lookup_controller(	stream<sessionLookupQuery>&			rxEng2sLookup_req,
								stream<sessionLookupReply>&			sLookup2rxEng_rsp,
								stream<ap_uint<16> >&				stateTable2sLookup_releaseSession,
								stream<ap_uint<16> >&				sLookup2portTable_releasePort,
								stream<txAppLookupQuery>&					txApp2sLookup_req,
								stream<sessionLookupReply>&			sLookup2txApp_rsp,
								stream<ap_uint<16> >&				txEng2sLookup_rev_req,
								stream<fourTuple>&					sLookup2txEng_rev_rsp,
								stream<rtlSessionLookupRequest>&	sessionLookup_req,
								stream<rtlSessionLookupReply>&		sessionLookup_rsp,
								stream<rtlSessionUpdateRequest>&	sessionUpdate_req,
								stream<rtlSessionUpdateReply>&		sessionUpdate_rsp,
								stream<ifIdInsert>&					sLookup2ifIdTable_insert,
								//ap_uint<16>&						relSessionCount,
								ap_uint<16>&						regSessionCount,
								ap_uint<32*NUM_INTERFACES>							myIpAddress);

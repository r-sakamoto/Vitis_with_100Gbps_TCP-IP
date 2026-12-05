/*
 * Multiple local interfaces on one network stack.
 *
 * The stack serves NUM_INTERFACES local addresses with one copy of its
 * logic. Every interface has its own IPv4 and MAC address; the modules get
 * them as packed inputs with interface i in bits [32*i+31:32*i] (IP) and
 * [48*i+47:48*i] (MAC), each in the byte order the single address inputs
 * always had. What belongs to which interface is decided from the local IP
 * address of a packet.
 */
#ifndef INTERFACES_HPP
#define INTERFACES_HPP

#include <ap_int.h>

#ifndef IF_ID_BITS
#define IF_ID_BITS 2
#define NUM_INTERFACES (1 << IF_ID_BITS)
#endif

typedef ap_uint<IF_ID_BITS>			ifId_t;
typedef ap_uint<32*NUM_INTERFACES>	ifIpAddresses;
typedef ap_uint<48*NUM_INTERFACES>	ifMacAddresses;

/** IP address of one interface. */
inline ap_uint<32> ifIpAddress(ifIpAddresses myIpAddress, ifId_t ifId)
{
#pragma HLS INLINE
	ap_uint<32> ip = 0;
	for (int i = 0; i < NUM_INTERFACES; i++)
	{
		if (ifId == i)
		{
			ip = myIpAddress(32*i+31, 32*i);
		}
	}
	return ip;
}

/** MAC address of one interface. */
inline ap_uint<48> ifMacAddress(ifMacAddresses myMacAddress, ifId_t ifId)
{
#pragma HLS INLINE
	ap_uint<48> mac = 0;
	for (int i = 0; i < NUM_INTERFACES; i++)
	{
		if (ifId == i)
		{
			mac = myMacAddress(48*i+47, 48*i);
		}
	}
	return mac;
}

/** True if the address belongs to one of the interfaces. */
inline bool isIfIpAddress(ifIpAddresses myIpAddress, ap_uint<32> ip)
{
#pragma HLS INLINE
	bool match = false;
	for (int i = 0; i < NUM_INTERFACES; i++)
	{
		if (ip == myIpAddress(32*i+31, 32*i))
		{
			match = true;
		}
	}
	return match;
}

/** Interface a local IP address belongs to; the lowest one if several
 *  interfaces have the address, interface 0 if none has (which is what a
 *  stack with a single address did with every packet).
 */
inline ifId_t ifIdOfIpAddress(ifIpAddresses myIpAddress, ap_uint<32> ip)
{
#pragma HLS INLINE
	ifId_t ifId = 0;
	for (int i = NUM_INTERFACES-1; i > 0; i--)
	{
		if (ip == myIpAddress(32*i+31, 32*i))
		{
			ifId = i;
		}
	}
	return ifId;
}

#endif

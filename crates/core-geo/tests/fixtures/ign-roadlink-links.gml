<?xml version='1.0' encoding='UTF-8'?>
<!-- Hand-written sample following the INSPIRE Transport Networks schema (tn-ro:RoadLink).
     Invented geometry and names: it is a parser fixture, not a copy of a service response. -->
<wfs:FeatureCollection xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
  xmlns:wfs="http://www.opengis.net/wfs/2.0"
  xmlns:gml="http://www.opengis.net/gml/3.2"
  xmlns:net="http://inspire.ec.europa.eu/schemas/net/4.0"
  xmlns:base="http://inspire.ec.europa.eu/schemas/base/3.3"
  xmlns:tn="http://inspire.ec.europa.eu/schemas/tn/4.0"
  xmlns:tn-ro="http://inspire.ec.europa.eu/schemas/tn-ro/4.0"
  xmlns:xlink="http://www.w3.org/1999/xlink"
  timeStamp="2026-01-01T00:00:00Z" numberMatched="3" numberReturned="3">
  <wfs:member>
    <tn-ro:RoadLink gml:id="TN-RO_ROADLINK_VIAL_TR500000000001">
      <net:inspireId>
        <base:Identifier>
          <base:localId>VIAL_TR500000000001</base:localId>
          <base:namespace>TEST</base:namespace>
        </base:Identifier>
      </net:inspireId>
      <net:centrelineGeometry>
        <gml:LineString gml:id="TN-RO_ROADLINK_VIAL_TR500000000001_NET_CENTRELINEGEOMETRY"
          srsName="http://www.opengis.net/def/crs/EPSG/0/4258">
          <gml:posList>41.601000 0.800000 41.602000 0.801000 41.603000 0.802000</gml:posList>
        </gml:LineString>
      </net:centrelineGeometry>
      <net:fictitious>false</net:fictitious>
      <tn-ro:numberOfLanes>2</tn-ro:numberOfLanes>
      <tn-ro:width uom="m">6.6</tn-ro:width>
      <tn-ro:surfaceCategory xlink:href="http://inspire.ec.europa.eu/codelist/RoadSurfaceCategoryValue/paved"/>
      <tn-ro:speedLimit>
        <tn-ro:direction xlink:href="https://inspire.ec.europa.eu/codelist/LinkDirectionValue/bothDirections"/>
        <tn-ro:speedLimitValue uom="km/h">70</tn-ro:speedLimitValue>
      </tn-ro:speedLimit>
      <tn-ro:formOfWay xlink:href="http://inspire.ec.europa.eu/codelist/FormOfWayValue/singleCarriageway"/>
      <tn-ro:functionalRoadClass xlink:href="http://inspire.ec.europa.eu/codelist/FunctionalRoadClassValue/secondClass"/>
      <tn-ro:roadName>CAMINO DEL ROBLE</tn-ro:roadName>
    </tn-ro:RoadLink>
  </wfs:member>
  <wfs:member>
    <tn-ro:RoadLink gml:id="TN-RO_ROADLINK_VIAL_TR500000000002">
      <net:centrelineGeometry>
        <gml:LineString gml:id="TN-RO_ROADLINK_VIAL_TR500000000002_NET_CENTRELINEGEOMETRY"
          srsName="http://www.opengis.net/def/crs/EPSG/0/4258">
          <gml:posList>41.604000 0.803000 41.605000 0.804000</gml:posList>
        </gml:LineString>
      </net:centrelineGeometry>
      <net:fictitious>false</net:fictitious>
      <tn-ro:surfaceCategory xsi:nil="true" nilReason="other:unpopulated"/>
      <tn-ro:numberOfLanes>1</tn-ro:numberOfLanes>
    </tn-ro:RoadLink>
  </wfs:member>
  <wfs:member>
    <tn-ro:RoadLink gml:id="TN-RO_ROADLINK_VIAL_TR500000000003">
      <net:centrelineGeometry>
        <gml:LineString gml:id="TN-RO_ROADLINK_VIAL_TR500000000003_NET_CENTRELINEGEOMETRY"
          srsName="urn:ogc:def:crs:OGC:1.3:CRS84">
          <gml:posList>0.8050000 41.6060000 0.8060000 41.6070000</gml:posList>
        </gml:LineString>
      </net:centrelineGeometry>
      <net:fictitious>true</net:fictitious>
    </tn-ro:RoadLink>
  </wfs:member>
</wfs:FeatureCollection>
